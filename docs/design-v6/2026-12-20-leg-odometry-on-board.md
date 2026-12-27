# The leg odometry in the firmware, behind a build option (2026-12-20)

*A dated record for #88. The estimator and what it is worth: [2026-12-18](2026-12-18-leg-odometry.md). This is how
the firmware runs it, what was checked without the robot, and what the robot session has to do.*

## What there is

`make firmware LEG_ODOM=1` builds an image (`build/firmware-legodom`) that runs `components/legodom` on every servo
read the loops make. **Off by default**, and the default image does not contain it. The contract is
[`main/leg_odom.h`](../../firmware/main/leg_odom.h).

| | armed (`ctrl`) | benched |
|---|---|---|
| ticks on | every 50 Hz tick, limp ones too, after the goals are written | every servo read of the flight recorder: each tick of a `pose` / `track` stream, else the 10 Hz idle samples |
| needs | nothing | `rec` on: with the recorder off the bench does not read the servos |
| traffic of its own | none | none |

The track player runs benched, so the bench half is the one the next walks use. There is one estimator: the pose carries
over from the bench to a run and back.

- **Inputs.** Register 56 and 60 of the twelve leg servos, from the tick's own SYNC READ, through the calibration's zero
  and direction; the IMU sample the tick already holds.
- **A bad reading holds the pose** for that tick: a leg servo that did not answer, no IMU sample, or one more than
  100 ms old. The next good tick takes up the motion in between.
- **Where it shows.** `stat` (pose, ticks, held ticks, mean and max cost per loop), and `odom` events in the flight
  record at 10 Hz.
- `stat odom reset` zeroes the pose and the counters; `stat odom time` times 50 ticks of made-up numbers on a bare
  board. They are forms of `stat` because the Wi-Fi CLI already allows that word, benched and armed.

## The yaw

The fused yaw (`imu::Sample::quat`), as the earlier record advises, and not the tick's gyro sample: from the bench's one
4 ms sample per tick the turn came out at 3.0 deg where the tracker saw 8.5.

The frame is the body's, after the IMU's mount rotation: x forward, y left, z up. The yaw is the turn about z, + to the
left, from the quaternion body -> world (w, x, y, z). How that was checked:

- On the robot's numbers: the 63 held-out walks (yaw 1.29 deg RMS against the overhead tracker) used the flight record's
  `quat`, which is a copy of the same field. The recorded walk in git goes through the firmware's path in
  `sim/sil/test_leg_odom_sil.py` and turns the way the tracker says (within 2.5 deg).
- On the host: the driver's own fusion, fed +0.5 rad/s about z for a second, gives a pose yaw of +0.5 rad, and -0.5 the
  other way. It equals the yaw the armed loop's heading hold steers on (`test_legodom.cpp`).
- Not checked: the mount rotation stored on the robot since the rebuild. Step 2 below does it by hand.

`imu bias`, `imu mount` and `imu reinit` restart the attitude and the odometry would read that as a turn: reset the pose
after them.

## On the link (2026-12-25)

The pose goes to the commander in a frame of its own behind each beacon; the layout and its rules are in
[control-channel.md](../control-channel.md#the-leg-odometry-pose). No command changed: on the radio it goes out unasked,
since a client that does not know the frame drops the datagram. On UART0 it waits for `stat odom tether on`, since a
reader there would take the bytes for text.

Checked on the host, not on a board: C++ against Python's bytes; the recorded robot walk through the firmware's path and
the frame, read by Python (within 1 um of the estimator); an older `commander.py` against a twin that sends the frame, and
today's against an older twin; `bipedd` over UDP and a pseudo-terminal. The default image still has main's code (every
loaded section byte for byte, against 8af1e595). `make firmware-legodom` builds the option in the pre-push gate, about
20 s, and fails if the default image contains it.

**`bipedd` does not publish it.** robo-control's schema already has a message, `PoseEstimate` (`robot/<id>/pose`), with
an `odom_pose`. Two things need a decision there first: how it says "no map" (its `state` is about `map_pose`), and where
the epoch goes (nothing in it marks a restart of the odometry frame). `Pose2D.yaw_rad` is also wrapped, this yaw is not.

## Checked without the robot

- **The default image is main's.** Built from the same directory at 25d3c3e1 with and without this change:
  every loaded section has the same bytes (`.flash.text`, `.iram0.text`, `.dram0.data`, `.flash.rodata`), `.bss` is the
  same size, and `ctrl_task`, `flight_rec` and `cli` disassemble the same. The image files differ in 64 bytes: the hash of
  the ELF file (its debug line numbers moved) and the checksum at the end.
- **The switched-on image** builds, 5 472 B larger (976 B of it RAM). Its deepest new path on the control task (the event's
  `snprintf`) needs about 2 KB of the 6 KB stack, added up from the main frames in the ELF file, not measured.
- **The firmware's path on simulated walks** (`libctrl_sil`, servo ticks and the robot's calibration, the same trajectories
  as the Python test): at most 6.9 mm (forward) and 5.8 mm (turn) off the torso at any tick, 0.7 mm off Python, which is
  the encoder's step.
- **The recorded robot walk** through the same path, hip loads included: within 1.5 mm of Python all along it, and within
  the 20 mm of the tracker that the Python test asks for.

## For the robot session

After #362: its flashes look for a stall in these loops, and must be the default image. One change per run holds here
too. `PORT` is the board's serial port.

**1. The cost, on the board alone** (no servos, no power board):

```sh
make firmware LEG_ODOM=1
idf.py -C firmware -B build/firmware-legodom -p PORT flash monitor
```
```
stat odom time          # one tick's arithmetic, mean and max us over 50
```

The armed tick's worst was 13.2 of its 20 ms on 2026-11-01. The command runs on core 0, next to Wi-Fi and the IMU, so the
mean is the number and the max is an upper bound. Over 1 ms: stop here and make it cheaper first.

**2. On the stand, servos on, torque off** (`tools/wcli.py` or the tether):

```sh
tools/flight_session.sh start legodom
.venv/bin/python tools/wcli.py rec              # must say ON
.venv/bin/python tools/wcli.py 'stat odom reset'
.venv/bin/python tools/wcli.py stat             # ticks go up at 10 Hz, held 0, yaw within a degree of 0
```

Turn the robot about 90 degrees to the left by hand, upright: `stat` must say about +90. A minus sign or a tilt is the IMU's
mount.

**3. The cost in the walking loop, then the pose.** Film with the overhead camera as on 2026-11-16 (the `emeet_*.mp4` and
`.pts` segments the index below reads).

```sh
.venv/bin/python tools/wcli.py 'stat odom reset'
.venv/bin/python experiments/roll-balance/track_host.py --T 4 --dir fwd --steps 8 --polls-in-ss --live --note "legodom fwd"
.venv/bin/python tools/wcli.py stat             # the bench line: mean, max; held should stay near 0
```

Ten forward, ten back and a few turns; reset before each. Then:

```sh
tools/flight_session.sh stop
.venv/bin/python experiments/leg-odometry/onboard.py SESSION.frec       # on board against Python: under 1 mm
.venv/bin/python experiments/leg-odometry/index_runs.py --logs 'experiments/roll-balance/results' \
    --cam CAMERA_DIR --frec FREC_DIR -o build/leg-odometry/runs.json
.venv/bin/python experiments/leg-odometry/extract.py flight build/leg-odometry/runs.json build/leg-odometry/data
.venv/bin/python experiments/leg-odometry/extract.py tags build/leg-odometry/runs.json build/leg-odometry/data -j 6
.venv/bin/python experiments/leg-odometry/evaluate.py build/leg-odometry/runs.json build/leg-odometry/data --split all --rows
.venv/bin/python experiments/leg-odometry/evaluate.py build/leg-odometry/runs.json build/leg-odometry/data --sensitivity
```

The last one fits the hip flex **per side** (#88, step 1). If the two sides come out 0.1 or more apart, the estimator
needs two values before anything relies on the pose. The evaluation works from the recorded ticks, so these walks can also be
walked with the default image; only `onboard.py` and `stat odom` need this one.

**4. Armed** (the policy on the stand, as [first-policy-stand.md](../first-policy-stand.md)): `stat` before and after a
minute. `late` must stay at 0 %, and `worst` may grow by no more than the odometry's own max.

**5. The pose on the link.** Over the radio, with the image of step 2 and the robot benched:

```sh
.venv/bin/python link/verify_udp.py --host ROBOT      # "N leg poses", about as many as beacons
```

Through the Pi: type `stat odom tether on` in the console's CLI; `bipedd`'s journal then says `leg odometry: the board
sends its pose`.

**6. Then** make the option the default or drop it.
