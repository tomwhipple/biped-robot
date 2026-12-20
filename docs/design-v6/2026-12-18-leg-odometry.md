# Leg odometry from joints, IMU and hip load, against the overhead tracker (2026-12-18)

*A dated record for #88, step 3. The estimator is [`link/leg_odom.py`](../../link/leg_odom.py), its float32
twin [`firmware/components/legodom`](../../firmware/components/legodom/include/legodom/legodom.h). The firmware's
loops run the twin behind a build option that is off by default
([2026-12-20](2026-12-20-leg-odometry-on-board.md)); nothing sends the pose over the link.*

## Result

On 63 recorded robot walks that the fit did not see (2026-11-16, track player, 774 steps), the net position
error between the two rests is **17.9 mm RMS, against 55.6 mm for the commanded strides summed**. The yaw error
is 1.3 deg RMS against 3.1. Commanded strides with a calibration of their own, fitted on the same runs as the
odometry's one number, come to 40.6 mm.

- **What made it work is the hip servos' load.** The hip roll link gives way past its encoder, so from the
  encoders alone the sideways error is 32.8 mm RMS. With one fitted number (0.67 rad per full servo load) it is
  12.7 mm.
- **On the walks that went somewhere** (19 of them, over 150 mm fore-aft), the error is 70 mm per metre, against
  154 for the commanded strides.
- **The yaw has to come from the IMU.** The yaw the legs alone give is 7.8 deg RMS off.
- **Fore-aft it reads 4.5 % long** on those 19 walks, the commanded strides 6.7 %. That may be the odometry or the
  camera's scale; this data cannot tell (below).
- **The one number holds only while both hips give alike** ("Limits"): set 0.2 apart, the two sides take the error to
  40 mm.

All of it is one robot, one day, one floor and one slow gait (4 s a step), at most 0.35 m of net travel.

## Method

Every control tick (details and the assumptions are in the module's docstring):

1. The hip roll link's angle: encoder + 0.67 rad x load. The load is the servo's register 60 as a share of full: its
   position controller's output, so goal minus position, not a sensed torque
   ([gear compliance record](2026-11-28-gear-compliance.md)).
2. Each sole's position from the torso, by the as-built leg, turned level by the IMU's roll and pitch.
3. Which foot is loaded: where the torso stands sideways between the soles (right foot below a quarter of the
   way, left above three quarters, linear between), and a foot more than 12 mm above the other carries nothing.
   No gait phase and no command is read.
4. The torso moves by minus the motion of the loaded sole. In double support both soles count, by their share.
5. The yaw is the IMU's fused yaw since the first tick.

On a tick with a joint, attitude or hip load that is not a number the pose holds; the next good tick takes up the
motion in between.

It assumes the loaded sole does not slide, the floor is level, and the other joints' play is small. The IMU's
fused yaw is used and not the recorded gyro sample: the bench ticks (about 40 Hz) carry one 4 ms gyro sample each,
and summing those undercounts the turn (run 113518: 3.0 deg, fused yaw 8.9, tracker 8.5).

## The data

295 track-player logs of 2026-11-16. 145 have overhead video over more than 90 % of the run and a flight record.
Split by place in time order: even = tune, odd = held out.

| split | scored | left out |
|---|---|---|
| tune | 64 runs, 699 steps | fell 3, under 3 steps 4, torso not tracked in half of the frames 1, board tags not seen 1 |
| held out | 63 runs, 774 steps | fell 4, under 3 steps 4, board tags not seen 1 |

The truth is the AprilTag tracker in `tools/vision` (the tag box on the torso, the tags on the board), every third
video frame. Per run the clock lag between video and flight record is found from the tag roll against the IMU
roll. The score is the net motion between the rests at both ends, 1.5 s each.

**Is the truth good enough?** For this question, yes; for the last few percent of scale, no.

- The tracker's own focal length scatters (982 to 1241 px over 128 runs), and the truth's scale moves about
  2.6 % per 50 px. It was pinned without the odometry: at the right focal length the standing torso's height over
  the board, against the height the encoders give, does not depend on where the robot stands. That is between
  1000 and 1050 px; 1025 is used.
- The conclusion does not hang on it. Held out, at 975 / 1025 / 1075 px: odometry 19.8 / 17.9 / 17.1 mm RMS,
  commanded strides 56.5 / 55.6 / 55.2, fore-aft over-read 7.6 / 4.5 / 1.6 %.
- A constant height difference of about 17 mm remains. The tag box's mount height is nominal; this was not followed up.
- The worst single frames (172, 146, 144 mm) are the video, not the odometry: each follows a hole of 1.6 to 2.4 s
  in the frames, after which the tracked torso crosses 130 to 160 mm within 0.2 s to where the odometry already is.
  49 of the 19164 frames are more than 60 mm off.

## The fit

One parameter, on the tune runs only. Net error RMS, mm:

| flex, rad per full load | 0 | 0.3 | 0.5 | 0.6 | 0.65 | 0.7 | 0.75 | 0.8 | 0.9 | 1.1 |
|---|---|---|---|---|---|---|---|---|---|---|
| net error | 36.9 | 25.8 | 20.1 | 18.3 | 17.8 | 17.9 | 18.8 | 20.8 | 28.0 | 47.4 |

Fitted per side, the two hips ask for the same: left 0.66, right 0.68 (tune 17.5 mm, held out 18.1; shared, 17.8
and 17.9). The weight band was set by reasoning and not scanned. Scaling fore-aft by -6 % would take the tune error from 20 to
16.5 mm (a fit made while the model was still being built). It was left out: it may be the camera's scale.

**The lift heights.** A sole this much higher than the other begins to count as lifted, and carries nothing. They
were set by reasoning, at 6 and 12 mm, and scanned afterwards. Net error RMS, mm:

| lift, mm | 3-6 | 4-8 | 5-10 | **6-12** | 8-14 | 12-24 |
|---|---|---|---|---|---|---|
| tune | 66.4 | 35.7 | 21.4 | 17.8 | 16.9 | 16.9 |
| held out | 77.5 | 40.0 | 22.5 | **17.9** | 17.2 | 17.7 |

The chosen pair stands next to a cliff: the margin is upwards only. Lower, it goes wrong fast; higher, nothing is lost
on these walks. It was left where it was: the tune runs gain 0.9 mm by going up, and a gait that lifts its feet
less than this one was not tried.

**Against the other measurement of the same give.** The [gear compliance record](2026-11-28-gear-compliance.md)
took it from the IMU's roll against the encoders, without any tracker: 4.65 deg on the left stance and 2.31 on the
right, at a hip roll duty of 8 to 9 % of stall. 0.67 rad per full load is 3.1 to 3.4 deg there: the same size, in
between. The two do not agree on the sides. That record has the left give about twice as much as the right, over
sessions from several weeks; this fit, on one day's walks, has them about equal. Why was not looked into.

## Held-out runs

Net error between the rests:

| method | RMS mm | median | p90 | max | x RMS | y RMS | mean per step, mm | yaw RMS, deg |
|---|---|---|---|---|---|---|---|---|
| **odometry** | **17.9** | 13.6 | 30.8 | 42.8 | 12.6 | 12.7 | 1.18 | 1.29 |
| without the load term | 36.6 | 23.7 | 46.4 | 108.4 | 16.1 | 32.8 | 2.35 | 1.29 |
| commanded strides | 55.6 | 37.5 | 92.1 | 162.3 | 35.1 | 43.2 | 3.72 | 3.14 |
| commanded strides, IMU yaw | 54.9 | 37.3 | 87.6 | 156.4 | | | 3.70 | 1.29 |
| commanded strides, calibrated | 40.6 | 22.8 | 59.3 | 129.4 | 12.9 | 38.4 | | |
| no motion at all | 162.4 | 82.7 | 304.5 | 354.3 | 154.1 | 51.4 | 10.13 | 3.72 |

"Calibrated" is a scale and a drift per step for each axis, fitted on the tune runs: fore-aft 0.923 x the command
+1.92 mm a step, sideways 1.030 x -1.28 mm. Fore-aft that is as good as the odometry (12.9 mm against 12.6), as long as
the robot walks as it did on the tune runs. What the odometry adds on these walks is the sideways motion (12.7
against 38.4) and the yaw.

Along the walks (every tracked frame, the sway included) the odometry is 16.0 mm RMS off.

Per metre of net travel, on the walks of more than 150 mm fore-aft:

| split | walks | odometry | without load | commanded | odometry's fore-aft over-read | commanded strides' |
|---|---|---|---|---|---|---|
| held out | 19 (5.1 m) | 70 mm | 86 mm | 154 mm | 4.5 % | 6.7 % |
| tune | 20 | 76 mm | 102 mm | 166 mm | 5.9 % | 6.6 % |

Per metre, the load term helps less than in the table above: it repairs the sideways error, and these walks go forward.

## In simulation

Track-player walks in the CPU plant ([`sim_walk.py`](../../experiments/leg-odometry/sim_walk.py), 6 steps, plant
`fit`), where the true pose is known. The plant gives no servo load, so the load term is off.

| walk | true net, mm | error with the links' own angles | worst tick | error with the encoders' angles |
|---|---|---|---|---|
| forward | 122.3, -46.2 | -0.5, 6.4 | 6.4 | -0.2, 53.1 |
| back | -118.6, -32.5 | -2.3, 5.6 | 6.1 | -1.4, 41.0 |
| side | 1.1, 24.1 | -1.0, 2.8 | 5.2 | -0.5, 13.8 |
| turn, 37.7 deg | 15.5, -25.9 | -4.9, 1.9 | 5.2 | -17.9, 31.2 |

So the arithmetic holds to a few millimetres, and the play past the encoder is the error that matters, as on the
robot. `sim/sil/test_leg_odom_sil.py` pins the forward walk and the turn to 10 mm at every tick.

## Tried and dropped

- **The loaded sole is flat, so its apparent tilt is play** (a correction from geometry, without the load): no gain
  on the tune runs once the load term was in, and worse on some simulated walks (-127 mm in place of -21 on the plant with
  the most play).
- **Yaw from the legs:** 7.8 deg RMS on the held-out runs.

## The C++ twin

Header only, no state outside the object: 38 sine / cosine and 2 arc tangent calls a tick. On the 100 ticks of
`leg_odom.golden()` float32 stays within 2e-6 m and rad of Python; `firmware/host/test_legodom.cpp` pins it to 5e-6.
`tests/test_leg_odom.py` holds the table and the constants of both sides together, and the kinematics to the plant.

## Limits

- Slow track-player walks on the board only. No fast gait, no policy walk, no carpet, nothing over 41 steps.
- Runs that fell are left out: a foot that slides or a body that tips breaks the assumptions.
- The yaw is the IMU's. The walks last minutes at most; drift over longer was not measured.
- The load was read in the bench loop. Whether the armed loop's load reading is as fresh was not checked, nor the
  time a step takes on the ESP32.
- 0.67 rad per full load belongs to the hips of 2026-11-16, at that day's servo gains (the load is the position
  error times the gain).
- **One flex value works only while both hips give alike.** The same held-out walks with the two sides set apart:

  | flex left / right | net error RMS, mm |
  |---|---|
  | 0.67 / 0.67 | 17.9 |
  | 0.77 / 0.57 | 40.4 |
  | 0.80 / 0.50 | 57.5 |
  | 0.90 / 0.45 | 81.4 |
  | no load term | 36.6 |
  | commanded strides | 55.6 |

  With the sides 0.2 off the load term already does more harm than good; two to one, as the gear compliance record has
  them, it is worse than the commanded strides. The left yoke broke on 2026-11-16 (#326) and is new, so the two hips
  need not be alike any more: the check on the repaired robot has to be done **per side**, before anything relies on
  the value. The estimator takes one value for both; if the sides differ it needs two.

## Again

```sh
python experiments/leg-odometry/index_runs.py --logs '~/code/robot*/experiments/roll-balance/results' \
    --cam <session 2026-11-16>/vision/cam --frec <session 2026-11-09> -o build/leg-odometry/runs.json
python experiments/leg-odometry/extract.py flight build/leg-odometry/runs.json build/leg-odometry/data
python experiments/leg-odometry/extract.py tags build/leg-odometry/runs.json build/leg-odometry/data -j 6
python experiments/leg-odometry/focal.py build/leg-odometry/data
python experiments/leg-odometry/evaluate.py build/leg-odometry/runs.json build/leg-odometry/data --scan
python experiments/leg-odometry/evaluate.py build/leg-odometry/runs.json build/leg-odometry/data --split held
python experiments/leg-odometry/evaluate.py build/leg-odometry/runs.json build/leg-odometry/data --sensitivity
python experiments/leg-odometry/sim_walk.py --dir fwd
```

The recordings stay on mira. One held-out walk is in git as numbers, for the test:
`experiments/leg-odometry/data/r4_varM_fwd20.json` (its error, 14.2 mm, is near the held-out median; it was picked
because the load term shows in it).
