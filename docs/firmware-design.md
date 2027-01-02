# Firmware design

*What runs on the ESP32 and why it is built the way it is. Usage (build,
flash, CLI, host tests) is [firmware/README.md](../firmware/README.md); the
wire protocol is [control-channel.md](control-channel.md); electrical is
[wiring.md](wiring.md); servo IDs and calibration values are
[servo-map.md](servo-map.md); first power-up is [bringup.md](bringup.md).*

**Status:** built, flashed and running on the v6 legs. Two joint sets
(§5.8):

- the **bus joint set** is the robot's 17 servos (`obs/bus_map.h`, the
  proposed ID map of [servo-map.md](servo-map.md) §2.1): calibration, the
  mechanical envelope, `pose`/`home`, the readback, the gain check, the
  telemetry joint block and the SIL arrays are all 17 wide;
- the **policy joint set** is what the compiled policy observes and commands:
  the v6 legs' 12 joints (6 per leg, plant `build/v6/sim/bimo_biped_v6legs.xml`),
  policy `robot_legs_walk16_act_s128r24`. A run that drives the arms has 16
  (the legs and the four arm joints, the neck held); profile `v6ar` builds
  one (§5.8).

The legs-only robot carries 12 servos, and its calibration marks the neck and
arms (IDs 13–17) not fitted.
The 17-joint port is done on the bus side and verified on the host (issue
#81), and a policy that drives the arms deploys and runs in the SIL (#370).
A 17-servo `pose` on the bench, the arms' calibration in the plant's frame,
and an arm policy's first run on the robot remain (§8).

## 1. Job description

The board runs the robot. Every 20 ms (50 Hz) the control task `ctrl`
(`main/ctrl_task.cpp`):

1. drains the command mailbox, feeding every frame to the arm and home
   latches (in both modes) and to the link watchdog (armed only);
2. reads every fitted servo's position and speed in one SYNC READ on the
   1 Mbaud servo bus;
3. takes the latest attitude and the tick-averaged gyro from the 250 Hz IMU
   sampler;
4. updates the pack guard (the lower of servo register 62 and the INA219's
   pack voltage) and the fall latch;
5. if any safety state says limp — pack latched off, fallen, link `RELAX`,
   `ESTOP` — releases torque, reports, and stops there;
6. otherwise assembles the observation exactly as the simulator defines it,
   runs the policy, maps actions to joint angles, shapes them, blends them
   during the takeover ramp, and writes every target plus a per-servo goal
   speed in one SYNC WRITE, together with a hold target for every fitted
   servo the policy does not drive;
7. publishes telemetry, the measured pose for the beacon and, when enabled,
   the observation dump.

Benched, it does only steps 1 and 3 (so the attitude filter has converged by
the time the loop arms) and touches nothing else.

Non-goals: navigation (the robot is command-conditioned, and no loop steers on
a pose; the leg odometry, `components/legodom`, is a build option that only
reports), camera processing (the Pi's job), changing the policy without a
reflash, full-rate logging.

## 2. Language and house rules

**C++17 on ESP-IDF v5.4**, not the Arduino core: ESP-IDF gives deterministic
task control, dual-core pinning and first-party UART/I²C/timer APIs. The
safety story here is timing and torque-release semantics rather than memory
bugs, and the loop is small and heap-free, which is why the house rules
below are enough and Rust is not needed.

- **No heap after init.** Every task, queue and buffer is statically
  allocated in `app_main` or at file scope; driver allocation happens once at
  init. The exceptions are buffers of single bench commands (`track`, `bno`,
  `nettime`, `imu ring`), which say so when the heap cannot hold them.
- **Static RAM has a floor.** The linker takes at most 180,736 B of static DRAM
  (`dram0_0_seg`); the heap gets what is left of it plus the RAM the linker cannot
  use. `make firmware` prints what an image leaves and fails under 8 KB
  (`tools/fw_ram.py`). The two get-up profiles leave the least, the same to the
  byte, so the pre-push hook builds `v6arkneel` with power lite.
- `-Wall -Wextra -Werror`, no exceptions, no RTTI (`firmware/CMakeLists.txt`,
  `sdkconfig.defaults`); the host build adds `-Wshadow -Wconversion
  -Wsign-conversion`.
- Every datum that crosses cores goes through a FreeRTOS queue or an atomic
  and has exactly one writer. No mutex in the control path.
- Fixed-size types only.
- The pure modules compile and run on the host under ASan/UBSan (§7).

## 3. Hardware

`main/board.h` is the authority and cites the vendor schematic.

| | |
|---|---|
| board | Waveshare **General Driver for Robots** rev 1.2; ESP32-D0WD-V3 rev 3.1, dual LX6 at 240 MHz, 4 MB flash, no PSRAM; partition table `firmware/partitions.csv` (a 3 MB app, NVS at the stock 0x9000) |
| servo bus | UART1, **GPIO 18 RX / GPIO 19 TX**, 1 Mbaud 8N1; half-duplex direction switched in hardware off the TX line (no direction GPIO). Feetech STS3215, ST protocol (little-endian) |
| host link | UART0 at 115200 over the CP2102N on the USB-C port silkscreened `USB`. The port silkscreened `LIDAR` is a second bridge that enumerates but never flashes |
| I²C | **GPIO 32 SDA / 33 SCL** at 400 kHz, also on header P1. QMI8658C IMU at 0x6B (used); AK09918C magnetometer at 0x0C (unused: beside the servos it measures their current, not north); BMP280 at 0x77 on the schematic (did not answer the bench scan; unused); INA219 power monitor at 0x42 (the pack voltage, below). 0x4A/0x4B are reserved for a BNO085 on P1 |
| pack voltage | two senses. Servo register 62 (0.1 V), from the first servo that answers each armed tick. The INA219 (0x42, 4 mV): the pack at the buck's `VIN`, read at 10 Hz by the bench loop (`benchloop`) in both modes, independent of the servo bus ("The pack sense" below) |
| power lite (a build option, §5.6) | IO16 `SERVO_EN` (P3, output), IO4 `ESTOP_N` (H2, input with the pull-up), GPIO34 `RAIL_V` (H3, ADC1 at 11 dB). Without the board, GPIO 4 is H2's WS2812 net; nothing in the firmware drives it |
| OLED, RTC | none; wall-clock time comes from SNTP ([control-channel.md](control-channel.md#time-on-the-wire)) |

`imu scan` lists what answers on the I²C bus.

### The pack sense

The INA219 shares the I²C bus with the IMU (one mutex, `imu/qmi8658.h`
`devRead`). Its read is kept off the control loop and bounded
(`main/pack_sense.cpp`, the pure half in `battguard/pack.h`):

- **Not in the control loop.** The `benchloop` task reads it (core 1, priority
  3: below `ctrl`, which never takes the I²C lock); `ctrl` loads two atomics
  (`g_pack_mv`, and `g_pack_reads`, whose count tells it the reading is fresh).
- **One register, 10 Hz.** The bus-voltage register (2 bytes): about 0.15 ms
  on the 400 kHz bus. The 250 Hz sampler waits that out at most once in 25
  samples, inside its 4 ms period. The chip needs no calibration for the bus
  voltage; at attach the firmware reads its configuration and resets it only
  if its mode does not convert the bus continuously (a power-down or
  triggered chip would repeat one old reading).
- **Bounded waits.** The lock wait and the transfer each give up after 5 ms.
- **A missing chip costs nothing.** Three failures in a row (a NAK, a
  timeout, a reading over 16 V) make it missing: then one try every 2 s.
- **Unknown, never stale.** No good read for 1 s is 0, "no reading", in the
  beacon and to the guard; `ctrl` also treats a read count that has not moved
  for 50 ticks as none, so a blocked bench loop cannot hand the guard an
  old value.
- **One device handle.** It is made once and kept across failed reads (no
  allocation per retry). `imu reinit` deletes the bus, so the handle is
  removed first, under the bus lock and checked (a refusal keeps the handle
  and the reinit is not done), and re-made on the next read. Both run with
  the bench lock held (the reinit on `housekeeping`, the read on `benchloop`),
  so never at once.

### The IMU

The QMI8658C is a raw 6-axis part, so attitude fusion runs on the ESP32:
`imu::Fusion`, a complementary filter (accelerometer gain 0.5/s, crossover
near 0.08 Hz; the gravity correction is skipped whenever |accel| leaves
(1 ± 0.15) g, so a footfall does not drag the estimate). A core-0 task
(`main/imu_sampler.cpp`) reads the part and runs the filter every 4 ms
(250 Hz); the control tick takes the latest attitude plus the gyro
**averaged over the tick**, which anti-aliases it (`imu avg off` hands over
the latest 4 ms sample instead). Full scales are ±8 g and ±1024 °/s.

The policy's `up` is the torso z-axis in the **world** frame, the sim's
`framezaxis`. Gravity cannot observe yaw and no magnetometer is used, so the
fused yaw is a drifting gyro integral. The driver therefore strips the ZYX
yaw from the quaternion before taking `up`
(`imu::upYawStrippedFromQuaternion`), which equals the sim's `up` at zero
yaw, where every sim episode starts.

Calibration is stored in NVS (§5.4) and is specific to how the board is
mounted; the values below were measured on the prototype unless they say
otherwise.

- **Gyro bias is not optional.** The untrimmed zero-rate offset is
  ~0.45 rad/s on x; against the 0.5/s filter gain that settles at about 64°
  of attitude error. Calibrate with `imu bias` **with the board installed,
  the body in the standing pose**: bias moves with orientation and
  temperature. A bench calibration later bolted into the prototype's pelvis
  left ~1°/s of heading drift; calibrated in place it is 0.07°/s.
- **Mount** (`imu mount`). In the prototype the board stands vertical and
  transverse in the pelvis, so sensor→body is a ~90° rotation, not a trim.
  Measured (w x y z): `0.505654 0.494116 0.485838 0.513931` — chip +Y up,
  chip +Z **forward**. Gravity alone cannot tell this from the same mount
  flipped 180° about the vertical; check any mount with a deliberate tilt.
  Leaning the body forward must give `projgrav.x` negative and `up.x`
  positive (`imu` prints both).
  On the robot's earlier torso it measured `0.5402 0.4686 -0.4945 -0.4940`.
  Torso v9 turns the board half round about the chip's z axis, which
  **predicts** `0.4940 -0.4945 -0.4686 0.5402` (nominal `0.5 -0.5 -0.5 0.5`:
  chip +X left, +Y down, +Z aft); not yet measured
  ([the bench script](design-v6/2026-12-29-v9-bench-bringup.md)).
- **Gyro scale** (`imu gscale x y z`, its own NVS record, unity when absent).
  The sensor x gyro over-reads by 18 % against the accelerometer's tilt;
  y and z by 2–3 %.
- `applyImuCalFromNvs()` applies bias, mount and scale at boot and again
  after `imu reinit`.

Also:

- **The on-chip AttitudeEngine does not work on this silicon.** Enabling it
  leaves the dQ/dV registers holding static bytes. The part reports revision
  0x7C; the datasheet (QST rev 0.6, ADVANCE INFORMATION) documents 0x79. The
  driver probes for AE at init and falls back to the raw path; `imu ae`
  re-runs the check.
- **I²C bus recovery at init.** A reset that lands mid-transaction can leave
  the sensor holding SDA low; the driver clocks it free. If the part still
  does not answer, the loop runs on `imu::StubImu` (level and still), the
  boot log says so, and arming is refused ("Silent IMU", §5.6).
- The upgrade path is a BNO085 on P1: a driver change plus one 4-wire cable.

## 4. Tick budget, tasks and cores

| task | core | priority | job |
|---|---|---|---|
| `ctrl` | 1 | `configMAX_PRIORITIES - 2` | the §1 loop. An `esp_timer` fires every 20 ms and wakes it with `vTaskNotifyGiveFromISR`, so wake jitter is microseconds, not scheduler ticks |
| `link` | 0 | 5 | UART0 reader: demultiplexes binary command frames from CLI text lines; once a frame has come in on UART0, the 10 Hz beacon to that commander ([control-channel.md](control-channel.md#on-uart0)) |
| `wifi_link` | 0 | 5 | UDP command frames in on 4210; the 10 Hz telemetry beacon out on 4211 |
| `imu` | 0 | 4 | the 250 Hz IMU sampler and fusion |
| `flightrec` | 0 | 3 | drains the flight recorder's three rings to UDP 4220, 1 Hz hello ([flight-recorder.md](flight-recorder.md)) |
| `benchloop` | 1 | 3 | the bench loop, every 10 ms with the bench lock held: the rail, fall and flail guards, the home readback, pose streaming (`poseTick`: the pose stream, `balance`, the stance trim, the track player), the bench flight-recorder read, the INA219's pack voltage (10 Hz) (`main/bench_loop.h`) |
| `housekeeping` | 0 | 2 | the CLI (tether and Wi-Fi lines, one queue) and the link's arm and home requests, each with the bench lock held; UART telemetry while UART0 has no commander, the observation dump, and the bench loop's printed text to the tether and the Wi-Fi client |
| `wcli` | 0 | 1 | the authenticated Wi-Fi CLI's socket on UDP 4213: authenticates, queues lines for `housekeeping`, sends their output ([wifi-cli.md](wifi-cli.md)). Lowest on purpose: a datagram flood can starve only this task |

The WiFi/LwIP tasks stay on core 0 (IDF default), so nothing they do can
preempt `ctrl` -- or `benchloop`, which shares core 1 with `ctrl` alone (and
the `stream` identification task, also priority 3, while one runs). `ctrl` does
nothing but service its watchdog while benched, which is the only time the
bench loop drives the bus; armed, the bench loop's ticks find the bus taken
and return. All tasks are created once at init, and the control loop is
paced by the hardware timer, never by `vTaskDelay`. The bench loop keeps the
cadence it had on `housekeeping`: work, then a 10 ms sleep less the
recorder's bus time, with `poseTick` evaluating every 20 ms of that.

How data crosses cores (`main/shared.h` states the rules beside each item):

- **Command mailbox**: a length-1 queue written with `xQueueOverwrite` by
  both link tasks and read non-blocking by `ctrl`. Latest command wins; a
  stale command can never queue up behind a late tick.
- **Telemetry snapshot**: atomics with `ctrl` as the single writer. A read
  may tear across fields; every reader is a 10 Hz human-facing report.
- **Payloads too big to tear harmlessly** (the observation dump, the measured
  pose for the beacon) are double-buffered with a sequence counter; `ctrl`
  writes the slot the reader is not in, and a copy the writer overran is
  dropped, never reported.
- **IMU sample**: the one lock the tick takes is the sampler's `portMUX`
  critical section around a sample copy.
- **Flight records**: one lock-free single-producer ring per producer
  (`ctrl`, `housekeeping`, `benchloop`), drained by the `flightrec` task; a
  full ring drops the record and counts it, so no producer ever waits.
- **The bench lock** (`main/bench_loop.h`, core 0 ↔ core 1, never taken by
  `ctrl`): one FreeRTOS mutex that `housekeeping` holds for each CLI line and
  link edge and `benchloop` for each iteration, so the CLI's bench state (the
  stream, the track, the trim and balance, the home, the calibration) and the
  servo bus while benched have one task at a time. A line's reply is held in
  RAM while the loop plays or bench motion is pending (a home, a hold, a
  latched fall, an armed loop) and sent after the lock is released -- on
  Wi-Fi without waiting at all (the client is marked lagging) -- and the
  loop's own prints reach the tether and the Wi-Fi client through a lock-free
  text ring that `housekeeping` drains, so no wait on a full Wi-Fi window or
  UART buffer ever holds it. What still holds it is a command's own work:
  the bench-loop gate refuses the slow ones while the loop plays (#297).
- **Requests from the link** (arm and home edges) are counters bumped by
  `ctrl` and consumed by housekeeping, so each atomic keeps one writer.

Measured cost of each phase of the 20 ms tick, 10 servos, 240 MHz (`stat`
prints the live values — `us_read`, `us_imu`, `us_obs`, `us_net`,
`us_write`, `us_other` — plus overruns and the worst tick):

| phase | measured |
|---|---|
| SYNC READ, 10 servos | 2.80 ms |
| IMU burst read + fusion | 0.47 ms, in the sampler task; the tick only copies the sample |
| observation assembly + history | 0.02 ms |
| policy forward, 147 → 128 → 128 → 20 | 7.2 ms |
| SYNC WRITE | 0.07 ms |
| mailbox drain + watchdog | 0.07 ms |
| flight-recorder record (encode + ring push), when `rec` is on | not yet measured on the robot; `rec` prints the worst case ("push cost max ctrl"). It adds no bus traffic: the record is built from the SYNC READ above |
| leg odometry, `LEG_ODOM=1` images only | not yet measured on the robot; `stat` prints mean and max per loop, `stat odom time` times it on a bare board. No bus traffic either |

About 10 ms of the 20 ms tick is used, with 0 % late ticks on the prototype.
The SYNC READ covers the fitted servos only; at the measured ~0.28 ms per
servo, 17 would take about 4.8 ms, which has not been measured (`stat` on the
robot will).

A phase that always costs exactly its timeout is not slow; it is waiting on
a condition that cannot occur. `Bus::syncReadFeedback` requests only the
bytes still outstanding, because `uart_read_bytes()` returns only when it
has the full count: asking for the whole buffer makes every read sleep out
its timeout while the replies have long since landed.

Supervision:

- A tick that takes longer than two periods (40 ms) releases torque on every
  servo with one broadcast frame: the loop is no longer in control.
- The IDF task watchdog watches `ctrl` with a 1 s timeout. It reports only
  (`CONFIG_ESP_TASK_WDT_PANIC` is off) and does not reset the board.

## 5. Modules

```mermaid
graph LR
  UART[UART0 link<br/>core 0] -->|mailbox| LOOP
  UDP[WiFi/UDP link<br/>core 0] -->|mailbox| LOOP
  IMUS[IMU sampler 250 Hz<br/>core 0] -->|up + tick-avg gyro| LOOP
  subgraph core 1 - 50 Hz ctrl
    LOOP((tick)) --> RD[scsbus SYNC READ]
    RD --> OBS[obs assembler<br/>3 x 49 = 147]
    OBS --> NET[policy MLP<br/>147-128-128-20]
    NET --> SHP[command shaper<br/>+ takeover ramp]
    SHP --> LIM[motion limiter]
    LIM --> WR[scsbus SYNC WRITE<br/>+ goal speed]
    SAFE[link watchdog, fall latch fallguard,<br/>pack guard, operator stop, overrun => torque off;<br/>flail guard => hold] --- LOOP
  end
  CAL[NVS: servo cal, IMU cal] --> OBS
  LOOP -->|telemetry, pose, obsdump| HK[housekeeping + beacon<br/>core 0]
```

| module | what it is | on the host |
|---|---|---|
| `components/scsbus/` | Feetech SCS/STS protocol: packet codec and transactions (PING, READ/WRITE, REG WRITE + ACTION, RESET, SYNC READ, SYNC WRITE, torque enable incl. broadcast, EEPROM lock, ID change, set-middle, error-flag decode). The golden packets are the worked examples in Feetech's own protocol manual | tested against a scripted fake port |
| `components/linkproto/` | byte-exact port of `link/protocol.py`: frames, CRC, `Watchdog`, `ArmLatch`, `HomeLatch`, envelope clamps (the generated `cmd_envelope.h`), the bench diagnostic, the UART demux | golden vectors from the Python reference |
| `components/obs/` | observation assembler, history ring, gait clock, action ↔ angle ↔ tick maps, `Calibration`, `CommandShaper`, `MotionLimiter`, goal speed, velocity estimator; the bus joint map `bus_map.h` (hand-written) and the policy spec `obs_spec.h` (generated) | vectors from real `walker_env._obs()` frames; the bus map |
| `components/policy/` | static MLP forward pass. `weights.h` is generated | numpy golden vectors |
| `components/imu/` | `Imu` interface, frame maths and `Fusion` (pure); `qmi8658_idf.cpp`, the only file with I²C in it; `StubImu` | frame maths + fusion |
| `components/battguard/` | pack under-voltage guard; the INA219's register decode, read schedule and freshness, and how its reading joins register 62 (`pack.h`) | yes |
| `components/balance/` | the stance-leg roll PI behind the bench `pose ... B<L\|R>`, and the stance-hip trim behind `pose ... S<L\|R>` (§5.6) | yes, pinned to the sim twins |
| `components/gaitplay/` | the gait track behind `track`: rolling keyframe queue, interpolation, stop/rest, the phase → support-state map (§5.6) | yes, plus the SIL harness `host/sil_gait.cpp` |
| `components/fallguard/` | the one fall detector + pick-up rule both paths run (armed: 45 deg / 200 ms; bench: 30 deg / 100 ms; §5.6 "Fall guard") | yes, incl. the armed-to-bench hand-over |
| `components/flailguard/` | the armed loop's judge of the POLICY: pose / rate / tilt / chatter (§5.6 "Flail guard") | yes, incl. a replay of the 2026-11-01 flailing stand (`vectors/flail_vectors.h`) |
| `components/getup/` | a get-up policy trained around a recorded reference: plays the reference, makes the phase, and guards it until the robot stands (§5.9). Used only by a profile with a generated `obs/rise_ref.h` | yes, plus the plant through the SIL (`sim/sil/test_sil_getup.py`) |
| `components/walkref/` | the analytic walking controller a walk policy corrects, the twin of `sim/walk_ref_analytic.py`, and the player that runs it (§5.10). Used only by a profile with a generated `obs/walk_ref.h` | yes, on recorded episodes, plus the plant through the SIL (`sim/sil/test_sil_walk.py`) |
| `components/legodom/` | the leg odometry: planar pose from joint angles, fused yaw and hip load, the twin of `link/leg_odom.py`. Run by both loops on the servo read they already make, in images built with `LEG_ODOM=1` only (`main/leg_odom.h`; [the record](design-v6/2026-12-20-leg-odometry-on-board.md)) | yes, incl. the firmware's input path (`main/leg_odom_feed.h`) and the SIL walks |
| `main/` | everything that touches ESP-IDF: tasks, UART/WiFi/NVS/SNTP, the CLI (file list in [firmware/README.md](../firmware/README.md)) | the plain-data halves of `cal_store` and `obs_dump` |

### 5.1 Observation

The frame is the byte-exact on-board twin of `walker_env._obs()`. The obs
SPEC (ordering, scaling, history depth, joint table, action map, clock
flags, and the run's held servos and per-servo stiffness) **is exported
from the sim as a generated header so it cannot drift by hand**: `tools/gen_obs_spec.py --run <run>` writes `obs/obs_spec.h` from
the run's `config.json` and MJCF. Nothing downstream hardcodes a width.

One frame is 49 floats, and the policy sees three of them, newest first
(147):

```
q(10) | dq(10) | up(3) | linvel(3) | gyro(3) | prev_action(10) | height(1) | sin,cos(2) | cmd(7)
```

- **q**: servo position through the calibration (`stepsToAngle`). A servo
  that does not answer keeps its last angle and sets its fault bit.
- **dq**: servo register 58 (steps/s, sign-magnitude) in rad/s. A filtered
  finite difference is computed beside it and not used (§8).
- **up, gyro**: from the IMU sampler (§3).
- **linvel, height**: hard zeros. The run trains with `imu_obs`, because the
  robot has no sensor for either.
- **prev_action**: the raw policy output of the previous tick, not the shaped
  or ramped target, because that is what the policy saw in training.
- **phase**: a gait clock at the base `kGaitFreqHz`, generated per policy: the
  centre of the run's per-episode draw (`gait_freq_range`, U(1.25, 1.75) unless
  the run set `--gait-freq`, so 1.5 Hz). With `kSpeedClock` the rate is scaled by
  clip(sqrt(v / 0.35 m/s), 0.7, 1.25), v the commanded planar speed; with
  `kClockStandFreeze` the phase holds at a plain stand (|vx|, |vy|, |wz| ≤
  the stand band and |lift| < 0.5). Both flags come from the run, as in
  training. The stand band `obs::kStandBand` is 0.05, or the run's
  `cmd_stand_band` when it trained with another (the volume's band is
  0.0005, so any command the link delivers as non-zero is a walk;
  [training.md](training.md) §4). The walk-recovery and flail-guard stand
  gates and the trim's `clockWalking` read the same band.
- **cmd**: vx, vy, wz, crouch, lift, foot_dx, foot_dz (defaults 0, 0, 0, 1,
  0, 0, 0), from the watchdog: the operator's command only while `LIVE`,
  clamped to the trained envelope (generated from the run: forward, backward and lateral bands, turn limit, crouch floor). Crouch is the lower of the link's value
  and the pack guard's landing ramp; the travel channels are zeroed while the
  guard is latched.
- The history ring is refilled with the first frame after every arm (as
  `walker_env.reset()` does) and pushed after the policy has been fed.

Actions map to angles with `action_map = "full"`: 0 is the standing pose
(`kJointDefault`), ±1 are the policy range `kJointLo`/`kJointHi`,
piecewise-linear on each side. Angles become ticks through the calibration
and are clamped to that range.

### 5.2 Policy

- The arithmetic is brax's: the `running_statistics` normaliser
  x = (obs − mean) / std (no clip), **swish** hidden layers, a linear head
  2 × act_dim wide (mean ‖ log-std), and the deterministic action
  tanh(mean). The normaliser ships in the header beside the weights.
- The compiled-in net is 147 → 128 → 128 → 20: 38 036 weights plus a
  147-wide normaliser, ~150 KB of fp32 `constexpr` in flash `.rodata`, so
  DRAM is unaffected.
- `weights.h` is written by `tools/gen_policy_weights.py --run <run>` from
  the run's exported `.silw`; there is no argument-less default.
  `test_policy` asserts `kWeightsArePlaceholder == false` and
  `kWeightsRun == obs::kRunName`: the net and the observation spec come from
  the same run.
- `policy::forwardNet` takes the weights as a parameter and `forward()`
  binds it to the generated header, so the SIL library runs an exported
  `.silw` through the identical arithmetic. Only the act_dim mean logits of
  the head are computed; the log-std half is never read at inference.
- A policy profile may instead carry an **int8** net (`--quant int8`,
  `POLICY_WEIGHTS_Q8`, `policy/q8.h`): the way a net wider than (128, 128)
  fits the tick. §6.1 has the budget and the arithmetic.

### 5.3 Command shaper and goal speed

Written raw with goal speed 0 (unlimited), each 50 Hz target makes a servo
slam toward it at full speed (~3000 steps/s measured) and stop mid-tick: a
50 Hz velocity square wave on every joint. The act path therefore has two
stages, both in `components/obs`, so the SIL library runs them too:

- **`obs::CommandShaper`** (`obs/actuation.h`): three cascaded first-order
  lags, all poles at 10 Hz, each the exact zero-order-hold discretisation
  (stable for any pole, no overshoot, output inside the hull of its inputs).
  The commanded trajectory has continuous velocity and acceleration. It is
  reseeded from **measured** q on every torque (re)engage or bus handover,
  so the first shaped target is never a jump.
- **Per-servo goal speed** (register 46) in the same SYNC WRITE: the speed
  that closes the gap from the measured position to the shaped target in one
  tick, × 1.25, floored at 50 steps/s (0 would mean unlimited) and capped at
  3400. While tracking, that is the trajectory's own speed; under a
  disturbance the error term grows it, so smoothing costs no stiffness.
- 10 Hz is the strongest smoothing that kept SIL-vs-python referee parity in
  a closed-loop pole sweep; 8 Hz measurably cost task performance.
- `shape [hz]` sets the pole live; `shape 0` writes raw targets at unlimited
  speed. The SIL equivalent is `sil_set_shaper()`.

### 5.3a Motion limiter

The shaper smooths the policy's 50 Hz staircase but does not bound it: a large
target step still comes out as a fast shaped move, and the fast STS3215s
(~240–275 deg/s at full duty) then stop dead at the goal. The reaction torque
of such a stop can spin the robot on its stance foot.
**`obs::MotionLimiter`** (`obs/actuation.h`) bounds what goes to the servo.
It is the last stage before the angle → tick map, after the shaper and the
takeover ramp. Each tick, per policy joint, with state position `p` and
velocity `v`:

```
e  = target - p
vb = min(vmax, limitBrakeSpeed(|e|, amax, dt))     braking look-ahead
v += clamp(sign(e) * vb - v, -amax dt, +amax dt)
p += v dt
```

- **Braking look-ahead.** `limitBrakeSpeed` is the exact discrete-time
  stopping curve: the largest speed from which braking by `amax·dt` per tick
  stops exactly on the target. With `u = amax·dt²` and `m = dist/u`, take
  `k = ⌊(√(1+8m) − 1)/2⌋` whole braking ticks; then
  `v = amax·dt·(k + (m − k(k+1)/2)/(k+1))`. The curve is piecewise linear
  between the triangular numbers and tends to `√(2·amax·dist)`. A joint
  whose target holds still arrives on it with zero velocity and never
  passes it, and the stop takes the trapezoid's own time, rounded to the
  tick. The joint can overshoot only when the target moves back toward it
  faster than `amax` allows, and then by at most the `v²/(2·amax)` that the
  bound costs.
- **Jerk** (optional, `jmax`). The output is a boxcar (moving average) of
  the newest `taps = ⌈2·amax/(jmax·dt)⌉` ticks of `(p, v)`, at most 16. The
  output is a convex mix of limited positions, so it keeps the vmax and
  amax bounds and still never overshoots. Its jerk is at most
  `2·amax/(taps·dt) ≤ jmax`, and it delays the trajectory by
  `(taps − 1)/2` ticks.
- **Goal speed.** While the limiter is on, every policy joint's goal speed
  is the limited velocity × 1.25, floor 50, cap 3400 steps/s
  (`obs::limitGoalSpeedSteps`). The servo therefore slews along the limited
  profile and reaches each goal just before the next one. It no longer chases
  the measured gap at whatever speed that gap asks for. Held servos keep the
  gap law. Unlike the gap law, this speed does not grow under a
  disturbance. Whether that softens a pushed joint depends on how the servo
  applies register 46, which is a bench question.
- **Seeding.** The limiter is seeded from **measured** q at rest. It is
  invalidated wherever the shaper is: on a bus handover, a torque release,
  or an operator stop. The state is float, and the only transcendental is
  `sqrtf`.
- **Live.** `limit [off|on|<vmax> [<amax> [<jmax>]]]` takes deg/s, deg/s² and
  deg/s³, and is read every tick from three atomics (`shared.h`
  `g_limit_*`). vmax is written last, so a tick never sees an enable with
  half a config. Changing the limits keeps the state. The limiter is **off
  at boot**. `limit on` sets the proposed 200 deg/s and 2000 deg/s² with no
  jerk limit (`kLimit*`). A policy has to be trained with the limiter in its
  loop (`--fw-limit`, [training.md](training.md)) before it is deployed with
  the limiter on.
- The SIL equivalents are `sil_set_limiter()`, and `sil_limit_trace()` for
  the pure law. `tests/test_fw_limit.py` pins the training env, the referee
  and `sim/fw_limit.py` to the compiled code through `sil_limit_trace()`.

### 5.4 Calibration in NVS

- **Two mechanisms, not interchangeable.** `middle <id>` writes the servo's
  own offset (register 40 ← 128); it lives in the servo's EEPROM and travels
  with the servo. `cal …` writes the firmware's per-joint `zero_steps` and
  `dir` to NVS; `dir` is something the servo cannot express. `middle` at the
  neutral pose first, then `cal zero` to absorb the residual the horn
  splines cannot. Procedure: [bringup.md](bringup.md); the values:
  [servo-map.md](servo-map.md).
- **Servo blob** (`main/cal_store.h`): magic `BMC1`, version 4, indexed by
  bus joint, every row in the plant's frame: the joint count (17), `zero_steps`, `dir` and `fitted` per bus
  joint, the bus map (`kBusServoId`) it was measured under, CRC-32. A
  joint-count or map mismatch rejects it: the robot boots uncalibrated and
  arming is refused.
- **Fitted** says which bus servos this robot carries. The loop, `pose`,
  `home`, `ping`, `volt` and the gain check touch fitted servos only, and
  `run` refuses unless every policy joint is fitted. `cal zero` over all
  joints sets it from who answers; `cal fit` sets it by hand. An arm (14-17)
  is fitted only by `cal set`, a plant-frame row typed in (#368): `cal zero`
  and `cal fit` leave an unfitted arm unfitted, `move` refuses it, and the
  defaults (`cal reset`, an uncalibrated boot) have the arms not fitted.
- **Migration.** A version-2 blob (the prototype's: 10 policy joints with
  their servo map) proves its map, so boot migrates it exactly: each servo's
  zero and direction on its bus joint, IDs 1–10 fitted, 11–17 not, re-saved
  as v4 under the same key. No re-calibration. A version-3 blob (same layout;
  its arm rows in the arms' home frame) migrates exactly for the legs and the
  neck, with the arms kept but not fitted, re-saved as v4. A version-1 blob, which
  carries no map, is adopted only if it equals the compiled as-built table
  exactly; `cal migrate` is the manual path. A migrated or restored row whose
  range crosses the encoder's 0/4095 seam is kept, named in the boot log, and
  makes `home` and `run` refuse (§5.5).
- **`main/asbuilt_cal.h`** holds that as-built table as a reference for the
  migration check, not as a default. NVS is the runtime source of truth.
  Change it and [servo-map.md](servo-map.md) in the same commit.
- **IMU blob** (`BMI1`): gyro bias and mount quaternion, kept separate so a
  servo-map change does not discard them. The gyro scale is its own record.
- **WiFi credentials** are NVS strings (`wifi <ssid> <psk>`), never in git.
- All NVS writes are bench-only: a flash write stalls both cores' cache, and
  with them the control tick.

### 5.5 Modes, arming and handover

- **Two modes, one bus owner, no lock.** `kBench` (boot default): torque
  released, the CLI owns the bus, `ctrl` only drains the mailbox, keeps
  the IMU filter warm and feeds the pack guard. `kRun`: `ctrl` owns the bus
  and bus-touching CLI commands are refused. The mode changes only between
  ticks; going to bench, `ctrl` releases torque and clears `g_ctrl_owns_bus`
  before the CLI may touch the bus.
- **The pack guard watches the bench too.** Benched, `ctrl` feeds it the
  INA219's reading alone (the bench's register 62 is one servo once a second,
  and none with power lite's rail off). Nothing moves on a trip, which goes
  straight to `VSAFE` (`Guard::benchUpdate`: no crouch to ride, so no 1.5 s
  landing in which the refusals do not yet hold); the latch
  refuses `rail on` and `home`, a hold that comes upright and still is
  released instead of homed (no home on a flat pack), and an arm goes limp
  at once
  (power lite: the rail drops, `RAIL_DOWN`). `ctrl` is the guard's one writer
  in both modes, so `batt reset` is a request it applies on its next tick.
- **One decision point.** `cmdMode()`, on the housekeeping task, decides every
  mode request: a typed `run`/`bench` and a wireless ARM edge alike. It
  refuses `run` without an as-built calibration from NVS, unless every
  driven servo's position-loop gains read back as expected (§5.7), or while
  the calibration does not fit the body: a leg or neck joint whose range
  crosses the encoder's seam, or that reads farther from home than its travel
  allows (`main/cal_guard.h`; typed `run force` skips this one). It
  records its verdict in `g_arm_result`, which the `BENCH` beacon carries.
- **Arming over the radio.** `ctrl` runs `linkproto::ArmLatch` on every
  drained frame in both modes and publishes each edge; housekeeping applies it
  between CLI lines with the bench lock held, so a wireless arm never lands
  inside a bench-mode bus command or a bench loop iteration. The latch outlives the watchdog, so it sees the 1 → 0 edge that
  ends a run.
- **Every arm starts clean**: a fresh watchdog, history ring, shaper,
  motion limiter, fall latch and takeover ramp.
- **Takeover ramp** (issue #29). For the first 1000 ms of acting ticks after
  an arm, the written targets blend from the pose measured at takeover to the
  policy's shaped targets. Without it the first acting tick snaps the joints
  from the bench hold to the policy's targets — a step training never
  produced — into an empty history. The ramp sits after the shaper and before
  the angle → tick map, so goal-speed streaming follows the blend;
  `prev_action` stays raw. It is not in the SIL library, which has no
  bench → run handover.
- **Home** (the wireless `HOME` edge, or typed `home`). Housekeeping benches
  the loop, waits for the handover, then — refused without calibration,
  while the pack guard holds torque off, or while the calibration does not
  fit the body (the check `run` makes; typed `home force` skips it) — enables torque and streams a
  minimum-jerk move of every fitted servo to its home angle (`main/home_pose.h`:
  the calibrated zero, plant 0, for the legs and the neck; the arms folded,
  the elbows at −100°), clamped to the mechanical envelope (duration from
  the longest move at 300 steps/s, 2.5–8 s). It then rolls each hip 5° out and back to take up roll play,
  reads every fitted servo back (±12 ticks) and **releases torque**; gear friction
  holds the stand. It reports `HOME_PENDING` while moving, then
  `DISARMED_HOME` or `HOME_NOT_REACHED`. It never arms.

### 5.6 Failsafes

**With power lite** (`BIMO_POWER_LITE`; [power-lite README](../pcb/power-lite/README.md),
"The firmware"; `components/railguard`, `main/power_rail.h`), the servos have power
only between an arm and the next limp. The rail is stepped first, at the top of every
tick in both modes, and a rail that is down benches the loop on that tick. A limp in
this list (the pack guard, the fall latch, RELAX, a link `ESTOP`) or a hard operator
stop also opens the relay and ends the run: `DISARMED_FALL`, `DISARMED_STOP` or
`RAIL_DOWN`. A hold (the flail guard, a soft stop) keeps the rail with its torque until
the bench home that follows has released it. A typed `rail on` / `rail off` works over
the Wi-Fi CLI too (`rail clear` and `rail panic` are tether-only); `rail` also reports
why the ESP32 last reset. Without the option none of this exists.

In the order the tick applies them:

1. **Pack guard** (`components/battguard`). The over-discharge
   protection that acts early: the pack has none, power lite's BMS cuts off
   only at about 2.5 V a cell (7.5 V), and the servos' own under-voltage flag
   trips near 6 V. Its input
   each tick is the lower of servo register 62 and the INA219's pack voltage
   (truncated to 0.1 V: on it, warn below 10.6 V and land below 10.0 V), or
   whichever of the two there is
   (`battguard::inputDv`). On 3S it warns at 10.5 V and lands at 9.9 V held
   for 25 ticks (0.5 s): travel commands go to zero and crouch ramps to 0.60
   (the lowest trained stance) over 1.5 s (`VLAND`), then torque goes off
   (`VSAFE`), latched until `batt reset` (bench only, after a pack swap) or a
   power cycle. A tick with neither reading is "no data", never 0 V. It runs
   benched too, on the INA219 alone (§5.5 has what a latch does there).
   Thresholds and the power path: [wiring.md](wiring.md).
2. **Fall latch** (`components/fallguard`, shared with the bench path; see
   "Fall guard" below). Torso tilt past 45 deg (`up_z` < 0.707) for 200 ms:
   report `FALLEN`, release torque, record `DISARMED_FALL` and bench the loop.
   This is tighter than walker_env's `fall_up_z` = 0.4 (66 deg), which stays
   the sim's episode end (`linkproto::kFallUpZ`): holding torque from 45 down
   to 66 deg only grinds the servos into the floor. Nothing here auto-clears
   or re-arms; the bench half takes the latch over and homes the robot (ends
   released) once it is picked up. Re-arming is a fresh ARM edge or `run`.
   `StubImu` pins `up_z` at 1 and never trips it, so an arm on the stub is
   refused unless forced. An IMU without a new reading for 100 ms ends the run
   the same way ("Silent IMU" below has both).
3. **Operator stop** (`linkproto::kFlagStop`, out of band: the link tasks
   count it in `g_op_stops` and never pass it to the latches or the
   watchdog). Hard (with `ESTOP`): release torque this tick, `DISARMED_STOP`,
   bench. Soft: hold (below), `DISARMED_STOP`, bench. `tools/estop.py` sends
   it; [control-channel.md](control-channel.md) has the wire rules.
4. **Link watchdog** (`linkproto::Watchdog`, armed only): `STAND` after
   250 ms without a valid frame (the command decays to the trained stand),
   `RELAX` after 5 s (torque off), `ESTOP` on the operator's flag (torque
   off, latched until a frame with `ENABLE` off). See
   [control-channel.md](control-channel.md).
5. **Flail guard** (`components/flailguard`, after the policy and the
   shaper, before the write; see "Flail guard" below): the policy doing
   something clearly wrong for its command. Hold, `DISARMED_FLAIL`, bench.
6. **Overrun**: a tick longer than 40 ms releases torque (§4).

Every limp state releases torque with one broadcast frame and invalidates
the shaper, so a re-engage reseeds from wherever the joints are. The two
**holds** (the flail guard and the soft operator stop) are the exception: the
tick writes every fitted servo's goal to the position it reported this tick
(one SYNC WRITE, torque on) and the bench handover that follows skips its
release, so the robot ends the run stiff where it was, not sagging.

The **mechanical envelope** (`main/mech_envelope.h`) is the per-bus-joint
measured or CAD-verified travel; the leg rows are the v6 legs plant's policy
range ([servo-map.md](servo-map.md) §3.3). Only the CLI's bench moves (`move`, `pose`,
`home`) clamp to it; the act path clamps to the policy range from
`obs_spec.h`. It pairs with [servo-map.md](servo-map.md). The CLI also
refuses a goal write to a servo whose torque is off (`torqueGate`), because
an STS goal write enables torque and moves the joint; `home` is the one
command that enables torque itself, by name. The bench rules are in
[AGENTS.md](../AGENTS.md).

**Bench balance** (`pose ... B<L|R>`, `balance`). The bench `pose` streamer
(`poseTick`, the `benchloop` task, 50 Hz) is open loop; `B<L|R>` adds a closed roll
loop for a one-leg stand. `B` names the **stance** leg (the foot that stays
down) and works identically for either side: no side-specific gain or offset.
Each tick the fused torso roll (`imu::Sample::up`, read with `robot::peekImu`,
which does not consume the gyro window `ctrl` averages) is compared with the
roll captured when the pose was issued. The reference is whatever the robot
reads at the shifted pose, so the IMU's absolute roll zero never enters. A PI
plus gyro damping (`components/balance/roll_pi.h`: `u = kp*err + ki*I + kd*w`,
`w` the body roll rate, the latest 4 ms gyro sample about the body x axis, +
= roll increasing, the same sign as the roll; output clamp, anti-windup that
freezes the integral while saturated) turns that error into a correction added to the
stance leg's ankle-roll and hip-roll targets, in joint radians through the
calibrated `dir`, then through the same envelope clamp (`clampTicks`) as every
bench write. The swing leg is untouched. The correction persists through the
hold after the min-jerk move ends, and ends at the next `pose`, `move`, `home`,
`release`/`torque`, or when the loop is armed (the next move then starts from
where the servos are). Safety: if the roll error passes the abort limit, or
the attitude read fails or is older than 100 ms, or the gyro rate is not
finite, the loop **aborts**: it stops making decisions and runs a fixed
open-loop sequence, chosen in sim ([2026-10-25-abort-policy-sim.md](../experiments/one-leg-stand/2026-10-25-abort-policy-sim.md)).
The correction u fades to zero over 0.3 s (min-jerk), then every joint of the
stream returns to the pose the `B` move started from (`s_traj_start`, the
double-support pre-lift pose) over 1.0 s, from wherever its nominal target
was at the abort: the lifted foot is put back down. Torque stays on
throughout and no step of the sequence reads the IMU, so a dead IMU lands the
foot the same way. The abort is idempotent: the first cause and its numbers
stand. A message prints at the abort and at the landing; the loop then holds
the pre-lift pose until the next `pose` or `balance off`. `balance` prints
the gains, the live roll, the active correction in degrees and ticks and,
once aborted, the cause, the time, the error and u at the abort and the
phase (fading, landing, landed); `balance log` dumps the last 24 s at 25 Hz
(`BAL ms roll err u` in 0.01 deg, then the roll rate in 0.1 deg/s) followed,
after an abort, by `BALEVT abort <tip|imu> <ms> <err> <u>` and
`BALEVT landed <ms>`; `balance set <kp> <ki> <ankle> <hip>
[clamp_deg] [abort_deg] [kd] [decay_s] [land_s]` changes the gains and the
abort times (refused while engaged; the defaults are kp 0.3, ki 1.0,
kd 0.03, mixes +1/-1, clamp 10 deg, abort 12 deg, decay 0.3 s, land 1.0 s).
The pure sequence (`balance::abortProfile`, `landTarget`) is host-tested and
pinned to the sim twin `balance_abort.py`. An impulsive tip that is already
past a few rad/s at 12 deg falls under any policy; the sequence is for the
controller-caused and sensor-caused aborts. The sim twin and the gain sweep are in
[experiments/one-leg-stand](../experiments/one-leg-stand/README.md).

**Stance trim through the lift** (`pose ... S<L|R>[h]`, `trim`). The stepper's
own pelvis levelling on the 50 Hz tick (#297; the design and its sim evidence
are in [experiments/roll-balance](../experiments/roll-balance/README.md)).
`S` names the stance leg. Each tick it takes e = roll - the roll at the chain's
first pose. On L stance s = +1, on R s = -1.

    hike = clip(r*T[side] + kp*s*e, +-lim)    (the stepper's hike: + lifts the other hip)
    T[side] += ki*s*e*dt                      while closed, unsaturated and |e| <= learn, |T| <= tlim
    stance hip roll target += s*hike          through the calibrated dir and the envelope clamp

T is learned per stance side and kept from step to step. r ramps it in over
the chain's first move's own min-jerk progress. Only the stance hip roll moves.

**T is provisional within a chain.** A chain uses T as it integrates, but
what it leaves for the next chain is committed only if the chain was clean.
If the chain ends (release, abort, stop) with its peak |e| past `keep`, with
an abort, or after the hike sat at its clamp, T of that side goes back to its
value at the chain's begin. Defaults: learn 6 deg, keep 8 deg. Why: in the
hardware shuttle on 2026-11-12 a lift with too little shift tipped 9-10 deg
toward the lifted foot. T wound from 5.4 to the 14 deg limit, and the next
lifts started from that and failed too. The trim cannot fix an inboard CoM,
so it must not learn from one. `trim` prints the rule and whether the last
chain kept or put back T; the TS line ends in ` Tback` when it put it back.

The upper layer marks the phases on its poses:

| pose flag | phase | state | what the trim does |
|---|---|---|---|
| `S<L\|R>` | raise, swing | CLOSED | the law above; the first S pose takes the reference |
| `S<L\|R>h` | lowering | HOLD | the correction is frozen |
| no `S` | the next pose | FADE | linear to 0 over `fade`, then off |

- **Continuity.** While a correction is live every pose starts from the
  stream's nominal targets, so it is never counted twice. A new chain, on
  either side, leaves the previous chain's correction fading on its own hip.
- **Abort.** |e| past `abort`, or no usable attitude, freezes the correction
  and fades it. Nothing returns to a pre-lift pose and no other joint moves,
  so in a walking sequence the upper layer owns the foot. Torque stays on.
  The abort prints a `trim ABORT <side> ...` line at once, and stays latched
  until the next `trim` read reports it (`ABORTED since the last read`), so a
  later chain cannot hide it.
- **Holds without a chain.** `S<L|R>h` with no live chain on that side means
  no trim: no fresh reference, no T ramp; the pose runs plain.
- **All 12 leg joints.** An S pose must carry all 12 leg joints (the 17-target
  form); otherwise it is refused.
- **Stops.** `move`, `home`, `release`/`torque`, a fall, `STOP`, arming the
  loop or a single-frame pose stop it at once.
- **CLI.** `trim` prints the gains, the learned T, the state, e, hike and the
  joint correction. `trim set <kp> <ki> [lim] [tlim] [fade_s] [abort]` sets the
  gains; the defaults are kp 0.25, ki 1.0, lim 15 deg, tlim 14 deg, fade
  0.6 s, abort 15 deg. `trim T <L|R> <deg>` seeds T, `trim T clear` zeroes it,
  and `trim off` fades now.
- **Flight record.** The balance block carries the trim: states 5-9
  (`balance::TrimState`), integral = T, u = hike, hip_* = the correction.
- **Not combined.** `B<L|R>` and `S<L|R>` are refused in one pose.
- **Tests.** `components/balance/stance_trim` is host-tested and pinned to
  the Python twin `sim/stance_trim.py`.

**Gait track** (`components/gaitplay`, `track`; #297 B2). A queue of
time-stamped 12-leg keyframes the host appends WHILE it plays, sampled at the
50 Hz pose tick on the robot's own clock. It exists because the host has no
50 Hz joint-target path (a CLI pose costs ~100 ms), and a continuous sway needs
a target every tick. Each frame carries the gait phase φ and flags: kLift (a
foot lifts in this half cycle), kStepEnd (both feet down: a stop may end
here) and kRest (not on the timeline: the centred stand for that step end).
Ticks are Catmull-Rom between frames, φ linear.

- **Support state from the phase.** `gaitplay::supportFromPhase` maps φ
  (the policy convention: L swings while sin φ > 0) to the stance leg in
  single support (the middle half of each half cycle), the raise progress
  (its first 35 %) and the lowering (after 65 %). `balance::TrimDriver` turns
  that into the trim's begin / ramp / hold / fade, the same calls the S poses
  make. A policy's gait clock drives the same two functions.
- **Handover.** A single support can begin while the last one's correction
  is still fading. That happens when half a step is shorter than the fade:
  a policy's clock at 1.5 Hz, or the track below T = 1.2 s. The driver then
  hands that correction to a residual, which finishes its fade on its own
  hip while the new chain ramps in; it is never dropped in one tick. At the
  track's step times (T ≥ 2 s) the fade is over 0.4 s before the next ramp
  starts. The SIL shows the same handover roll rate and excursion with the
  residual, with the correction dropped, and with fades of 0.3-0.6 s
  (`experiments/roll-balance/handover.py`).
- **Rolling append.** `track add` takes up to 4 frames a line (42 hex digits
  each), during playback too. The queue holds 128 frames (12.8 s at 10 Hz;
  the host stays two steps ahead, at most 81 frames at 4 s a step). It is
  allocated from the heap at the first `track` command (4.7 KB), so an image
  that never plays a track pays nothing. A static 256-frame queue took the
  image to 99.8 % of static DRAM.
- **Ending.** `track stop`, or a queue that runs dry AT a step end, finishes
  the step, drops the rest and moves to that step end's rest pose (min-jerk,
  `track rest <ms>`, default 1 s). A queue that runs dry mid-step holds the
  last frame and says so. `track halt` is the walking-safe abort: the targets
  freeze where they are and the trim fades; nothing returns to a pre-lift
  pose. A trim abort freezes and fades only the correction; the track goes
  on. Anything that ends the trim (move, home, STOP, a fall, torque, arming)
  ends the track; `pose` and `sweep` are refused while it plays.
- **Lift gate** (`gaitplay/lift_gate.h`, CLI `liftgate`). A frame flagged
  `kGate` (flag bit 8: the host sets it on the last double-support frame at
  or before each lift-off) makes the player look at the body when its clock
  reaches that frame: level, |roll - roll_ds| <= lvl, and quiet, |roll rate|
  <= rate. Both: the clock goes on, no latency. Otherwise the clock is parked
  at that frame (every joint keeps its goal; the rolling upload goes on, the
  queue does not drain, `play t` stands still) until both have held for
  `dwell_ms` in a row; a hold past `timeout_ms` ends the track from this
  double support (`Track::abortToRest`: the rest pose of the last step end,
  or the pose as it is when none has passed; nothing is lifted) and prints
  `TS <n> <L|R> GATE-TIMEOUT held <ms> ms dev <deg> rate <deg/s>`, repeated
  by the `track` reply. While parked the trim sees double support, so no
  chain begins on an off-level body. roll_ds is a per-stance-side slow
  reference: seeded with the roll of the track's first tick, the first
  accepted gate of a side takes that side's roll, later ones move it by a
  quarter of the difference; only accepted rolls move it. No IMU attitude is
  not level (a gate frame holds). Defaults 3 deg, 15 deg/s, 150 ms, 3000 ms;
  `liftgate set <lvl> <rate> <dwell_ms> <timeout_ms>`, `liftgate on|off`,
  `liftgate` shows the thresholds, roll_ds and the counters (gates, holds,
  held ms, timeouts) since the last `track play`. A track with no `kGate`
  frame, or `liftgate off`, plays as without the gate. A `track stop` during
  a hold ends it at once (both feet down).
- **Scripted motions** (the get-up, #84). A program need not be a gait: with
  φ 0 and no kLift the trim never engages (`track play ... notrim`), and with
  kStepEnd on each motion's last frame and no kRest frame a stop (or the end
  of the queue) finishes the motion in progress and holds its end pose.
  `tools/getup_track.py` builds the supine get-up's legs this way: 122 frames
  for its 28.3 s, all queued before play, within 0.5° of the reference
  (record: [docs/design-v6/2026-11-30-getup-track-playback.md](design-v6/2026-11-30-getup-track-playback.md)).
  The track carries the 12 legs only: no neck, no arms.
- **Telemetry.** One line per single support, printed when it ends:
  `TS <n> <L|R> in <deg> out <deg> e <deg> T <deg> hike <deg> ok|ABORT[ Tback][ G <ms>]` (peak
  lean toward the swing foot and toward the stance side; e, T and hike at the
  end of the raise; `G` = the ms the lift gate held before this lift-off, 0 =
  none, absent on an ungated step). `track steps` repeats the last 16. The
  flight record carries the trim per tick, as for S poses, and the gate's
  hold / release / timeout lines as CLI output events.
- **Tests.** `host/test_gaitplay` (parse, rolling append, interpolation,
  stop / dry / rest, the phase map, the gate hooks), `host/test_lift_gate`
  (golden rows from `sim/lift_gate.py`, the twin) and the TrimDriver cases in
  `host/test_stance_trim`. `host/sil_gait.cpp` exposes the track + trim to
  Python: `experiments/roll-balance/sil_gait.py` plays the sway gait through
  them against the sim plant.

**Stance trim on the policy's gait clock** (`trim policy on|off`; #297 B2).
The same trim, armed: `ctrl_task` runs `balance::TrimDriver` on
`gaitplay::supportFromPhase(phase, clockWalking(cmd))` every control tick. It
sits after the shaper and the takeover ramp, before the motion limiter, and adds
the correction to the stance hip roll target. `clockWalking` is the training
envs' gate: vx, vy or wz past the stand band (`obs::kStandBand`), or the lift
channel past 0.5.

- **Off by default.** `trim policy on` copies the bench trim's kp, ki and
  learned T; the loop takes them at the next arm and never switches
  mid-run. It starts once the takeover ramp is over.
- **Status.** `trim policy` prints the state, the hike and T as the loop
  publishes them.
- **Training.** The same law runs in training: `walker_env` / `env_mjx`
  `stance_trim=True`, with `sim/trim_kernel.py` (numpy / jax) at the same
  point of the chain and the learned T drawn per episode
  (`stance_trim_T`).
- **Parity.** `sim/sil/test_trim_kernel.py` pins the kernel to the C++
  (`sil_trim_*`) and numpy to jax. `parity_test.py --stance-trim` (R18)
  holds CPU against MJX. The policy SIL (`sil_set_trim`, `host/test_sil`)
  runs it in the deployed control path.

**Online gyro bias at stand-still** (`imu::StillBias`, `imu bias online`). The fused yaw dead-reckons the
gyro, so any residual bias is heading drift. On 2026-11-12 it was −1.33 deg/s at rest, and it moved by
~0.1 deg/s between runs.
- **When it learns.** The driver feeds every raw read to a stand-still estimator. Still means every gyro
  axis within 2.9 deg/s of the current bias and |a| within 3 % of g, for ≥ 2 s. Housekeeping must also
  allow it: no pose stream, no track, not armed. While still, the bias follows the raw gyro with a 10 s
  time constant. Any motion freezes it and restarts the hold.
- **Seeding.** The NVS bias (and `imu bias`) seeds it.
- **Commands.** `imu bias online` shows it, `on` / `off` (on at boot), and `save` writes it to NVS
  (tether only). Nothing is written to NVS by itself.
- **Tests.** `host/test_fusion` (hold, convergence, freeze on motion / an accel bump / not allowed).

**Fall guard** (`components/fallguard`, `fall`). One module, one table of
limits, used by both control paths (Tom 2026-11-01: work towards one
policy-driven system, not a bench system and a policy system):

| path | owner | fall | on a fall |
|---|---|---|---|
| armed policy loop | `ctrl_task.cpp`, `Motion::kPolicy` | tilt > 45 deg (`up_z` < 0.707) for 200 ms | `FALLEN`, limp, `DISARMED_FALL`, bench the loop; hand the fall to the bench guard |
| bench (scripted `pose`/`home`, idle) | `cli.cpp` `fallTick`, `Motion::kBench` | tilt > 30 deg (`up_z` < 0.866) for 100 ms | stop the pose stream, balance and any home; torque off |

`linkproto::kFallUpZ` = 0.4 (66 deg) stays the **sim's** episode end and is no
longer used on the robot. The bench line is tighter because scripted motion
never leans on purpose (one-leg stands peak at the 12 deg balance abort).

Recovery is the same whichever path fell: while latched, `pose`/`move` are
refused; within 25 deg of upright **and** |gyro| < 1.0 rad/s continuously for
1 s (upright for a moment mid-tumble does not count; the line sits below the
30 deg bench fall line) runs `home`
by itself (2.5 s smooth, hip play take-up, readback, torque **released**) and
clears the latch. It never arms. An armed fall reaches the bench guard through
`g_armed_falls` (ctrl stores the tilt, then bumps the counter; the bench loop
latches its own `Detector` on a new count, before its mode gate, so the latch
is in place while ctrl is still handing the bus back; ctrl has already
released torque, so the hand-over writes nothing to the bus). From then on the
bench guard's pick-up rule drives the autohome exactly as after a bench fall
(host-tested: `test_fallguard` `testArmedFallHandsOverToBenchAutohome`). A
typed `home`, the wireless home, `fall clear` and a fresh arm each clear the
latch (a person deciding, looking at the robot). `fall` prints both limits,
the latch and which path it came from; `fall off` / `fall autohome off` turn
the bench guard / its autohome off (the armed latch is not switchable). Every
step is a flight-recorder `fall` event (code 10: a = motion, b = fell / picked
up / cleared), next to the `out` lines that say the same in words. A get-up
policy, which works lying down, has its own rule until it stands (§5.9); from
then on this one applies.

**Silent IMU** (`imu::lost`, `imu/imu.h`). When reads fail, the sampler goes on
handing out its last good sample, still marked valid, so the policy and every
guard would judge a frozen attitude. The armed loop therefore looks at the time
since the last good read. Past 100 ms (25 missed reads) the run ends on that
tick as a fall does: limp, `FALLEN`, `DISARMED_FALL`, a deliberate re-arm. This
holds in a get-up and a walk alike. The tether and the flight record's `fall`
event say `IMU LOST while armed: no new reading for N ms`.

- **A frozen IMU** (`imu::FrozenCheck`, in the driver). A part that hangs or has
  reset goes on answering with the same counts. Once the accelerometer's three
  values, or the gyro's three, have not changed for more than 20 ms, a read counts as
  no answer, so everything here follows 20 ms later than for a silent part. `imu`
  says `FROZEN`. The evidence is below.
- **In a hold** (a soft stop, a flail trip: benched, torque on) the robot goes
  limp too: `IMU LOST while holding`, `DISARMED_FALL`, no automatic home. A hold
  has two ways out, the autohome once it is upright and still and the bench fall guard
  past 30 deg, and both need the attitude. Without it the guard decides nothing, so the
  robot would stay stiff until someone came. The limit here is 150 ms (`imu::lostInHold`), not
  100: no policy runs on the attitude, and one I2C read that times out (100 ms) must not drop
  a robot that stands.

  | the robot | goes limp | keeps holding |
  |---|---|---|
  | standing | sags onto gear friction, and may tip | stands, until it is pushed; then it falls stiff |
  | falling, or lying | falls soft, as in every other fall | lands stiff, then pushes the servos against the floor |
  | on a stand, feet free | the legs hang | nothing gained |

  `fall off` turns this off with the rest of the bench guard, and the hold then stays;
  the tether says which when the hold starts. It covers the hold only: a `pose` or `home` on the
  bench goes on without an IMU. `imu reinit` is refused in a hold.

- **Coming back.** After a silence over 150 ms (`imu::reseed`), and after `imu
  reinit`, the driver sets the attitude from gravity at the first good read whose
  acceleration is within 15 % of g; until then the IMU counts as silent. Going on
  from the old one, or from level, a robot lying down read upright for 2 to 5 s.
  The limit is above the loop's 100 ms because the loop looks every 20 ms: a gap
  of 100 to 120 ms (one I2C read that times out) can pass unseen, and a fresh
  attitude would then turn the heading under a running policy.
- **Arming** is refused while the IMU is silent (`REFUSED: no new reading from
  the IMU ...`) and until it has answered for 1 s without a break (`REFUSED: the
  IMU has answered for only ...`, `imu::steady`). The wireless verdict is
  `DISARMED_FALL`; it has no name of its own.
- **`imu reinit`** is refused unless the loop is benched: the restart is itself a
  silence of 100 ms or more.
- **No automatic home.** The bench guard latches without its pick-up rule, and
  drops the rule from an armed run's fall it has already latched if the IMU goes
  silent after it. A part that has just failed does not start a motion. `home`, `fall clear`
  or a fresh arm clears the latch.
- **The limit.** Over the 71 096 armed ticks on record (13 boots, 2026-11) the
  sample was at most 5.2 ms old when the loop took it, and at most 5.7 ms over
  12.4 million bench ticks. Nothing lies between that and 100 ms.
- **The frozen limit.** From every flight record on mira (62 boots with a real
  IMU, 2026-10-30 to 11-21): 26.0 million pairs of successive samples, 71 058 of them
  armed. A record holds the last of the sampler's 4 ms reads before its tick, so a pair is mostly
  16 to 35 ms apart (armed: 20 ms). The accelerometer is stored as read, only scaled and turned into the
  body frame, so equal there means equal counts; two records of one sample would show
  in its time stamp, and there are none. All three accelerometer values repeat in one pair
  in 3800, at most three samples running (4 times), about what chance gives for
  independent readings; armed, at most two. The gyro's three (within half a count, because the
  bias is off and an armed record holds the tick's average) repeat as rarely, also at most
  three running, armed two. Stopping an armed run takes 120 ms without a change: six armed
  records in a row. The records do not show the reads in between; the 8764 pairs under
  12 ms apart hold no repeat.
- **The stub** answers every read, so it is never silent, and its constant
  reading does not pass through the driver's check. Its samples carry no
  time (`t_us` = 0, so a record's `imu_age_us` counts from boot), which is why
  the age is the sampler's own.
- **Arming on the stub** is refused (`REFUSED: no IMU answered at boot ...`,
  `imu::armCheck`), typed or wireless: no guard would see a fall. For a bench board without an IMU,
  `run stub force` on the tether lets one arm through. It is not stored, and `run force` (the
  calibration's) does not include it. After a hold on the stub nothing homes by itself.
- **Tests:** `test_fallguard` (the rules, the stub, the frozen reading through driver, sampler
  and loop, the hold, the hand-over), `sim/sil/test_sil_getup.py` and `test_sil_walk.py` (silent and
  frozen, before the arm, during a get-up, in a walk). The arm gate's and the
  hold's wiring in `cli.cpp` has no test: it builds for the ESP32 only.

**Flail guard** (`components/flailguard`, `flail`). The fall guard only fires
once the torso is going over. On 2026-11-01 the first armed policy stand
stood ~3.3 s, then the policy's targets chattered and swung (hip rolls to
-24/+22 deg, knees to -35..-95 deg, feet kicked high) and the robot never fell
on its own: the operator had to grab it and tilt it past 45 deg. The flail
guard judges the policy itself, every acting tick; any criterion trips:

| criterion | signal | limit | when |
|---|---|---|---|
| pose | any joint's written (shaped) target vs the trained stand pose | > 15 deg (per-joint table `poseLimitDeg`) for 300 ms | stand command only, after the 1 s takeover ramp |
| rate | torso \|gyro\|, EMA tau 0.2 s | > 1.5 rad/s | always |
| tilt | torso tilt | > 20 deg for 200 ms | always |
| chatter | mean over joints of \|d raw target / dt\| (before the shaper), EMA tau 0.1 s | > 7.0 rad/s (8 deg per tick) | always |

`flail stopgrace <ms>` (tether; 0..1000, 0 = off at every boot) makes `pose`,
and only `pose`, wait for the end of a stop: after a walk command ends it is
not judged while `standclock coast` is still finishing the step, for at most
that long. Walking pays the time back, ms for ms, so a dithering stick cannot
hold the guard off. The closing step holds a target over 15 deg for 0.3–0.4 s, so without
it a stop trips or not by where in the gait it lands. Evidence and limits:
[stop-pose-guard](../experiments/policy/stop-pose-guard/2026-12-28-stop-pose-guard.md).

Tuned on that recording (`tools/gen_flail_vectors.py` freezes its first 4 s
into `firmware/host/vectors/flail_vectors.h`; `test_flailguard` replays it):
in the clean first 3 s the peaks are rate 1.07 rad/s, chatter 3.9 rad/s,
written-target deviation 10.9 deg (never sustained), tilt 3.7 deg. On their
own, rate and chatter trip at 3.31 s, pose at 3.55 s; tilt never reached
20 deg until the operator tilted the robot (it would have tripped at 9.23 s;
the 45 deg fall guard tripped at 9.96 s). The guard as flashed trips at
**3.31 s**, about when the flailing became visible.

On a trip the policy's targets for that tick are not written; the servos
**hold** where they are (above), `DISARMED_FLAIL` goes in the beacon, the loop
benches without releasing torque, and the bench loop takes the hold over
(`g_armed_holds`; `cli.cpp` `flailTick`): flight-recorder `flail` event (code
11: a = criterion, b = held), then, once the robot is within 20 deg of
upright and |gyro| < 0.35 rad/s for 1 s, the ordinary `home` (2.5 s smooth,
play take-up, readback, torque released). Freeze-then-home rather than a
1 s ramp to home from inside the loop: the freeze stops putting energy in on
the trip tick, the trip comes early enough that the frozen pose is near the
stand, and the way back is the bench's verified `home` rather than a new
trajectory into a robot mid-disturbance. Past the bench fall line (30 deg /
100 ms) the bench fall guard goes limp and its pick-up rule takes over, as for
any bench fall; limp is never the flail guard's answer. A hold whose IMU goes
silent goes limp as well ("Silent IMU" above). `bench`, `release` (all
servos), or a `home`, `pose`, `track`, `sweep` or `run` that starts take the hold over; a
refused one, or one that only reports, does not. The commands for one servo (`release <id>`, `torque`, `middle`,
`move`, `stepresp`) keep it held and watched, but it no longer homes itself; `stream` is refused, because
its goals would stiffen the servo again after the hold went limp. `fall autohome off` leaves it held for a typed `home`. `flail` prints the limits and the holds since
boot; `flail off` stops judging (for deliberate experiments only). The
operator's soft stop runs the same hold. The SIL library does not mirror the
guard (it is a hardware stop, and the sim's columns must not move), except in
a get-up build, where it judges the stand at the end (§5.9), and a walk around
the walking reference (§5.10).

### 5.7 Position-loop gains (Plan B)

Plan B raises the position-loop P (register 21, with D in 22) on the roll and
knee servos ([DESIGN.md](../DESIGN.md) §4). Those values live in each servo's
EEPROM, and a factory reset or a swapped spare comes back at P = 32 without a
word. Two pieces, both in `components/scsbus/gains.{h,cpp}` and host-tested
against a scripted port:

- **The arm gate** (`checkPositionGains`): one 2-byte read at register 21 per
  driven servo, compared with the compiled table `main/servo_gains.h` (per
  servo ID; factory 32/32 on every row until the bench test, issue #73,
  measures the raised values). It runs at boot, after the torque-off
  broadcast, and again inside `cmdMode()` before every arm. A difference or a
  silent servo refuses the arm with `ArmResult::kRefusedGains`, and a failed
  boot check puts that verdict on the `BENCH` beacon before anyone asks.
- **The policy gate** comes first in the same arm path: a build whose
  compiled-in net is not a policy (`policy::kWeightsArePlaceholder` -- the
  scaffold, or a policy profile's untrained test net) refuses every arm with
  `ArmResult::kRefusedPolicy`.
- **The write** (`gains <id> <P> <D>`, `writePositionGains`): bench mode, one
  servo by ID, and only if that servo reports torque off. It unlocks the
  EEPROM (55 ← 0), writes 21/22 in one frame, locks it again (also on every
  failure path), waits 2 s for the commit and reads the pair back. It writes
  no goal and no torque register: a gain write with torque off does not move
  the servo, and the torque gate keeps it that way.

The table is compiled in rather than kept in NVS because it is a design value
with evidence behind it; the procedure is [servo-map.md](servo-map.md) §4.
It is cross-checked against the deployed policy at compile time: the run's
per-servo stiffness factor (`obs_spec.h` `kServoKpScale`, from its
`servo_kp_scale`; Plan B trains ×4 on hip roll, ankle roll and knee) must be
above 1 exactly where the table raises P. A Plan B policy flashed onto a
factory-P table, or the reverse, does not build. The factor-to-register
value is the bench measurement (#73), so the check is on the pattern.

### 5.8 Bus joints and policy joints

The robot carries 17 servos; the policy it runs may drive fewer (the v6 legs'
12 today; a run that drives the arms 16, holding the neck). So the firmware
keeps two joint sets and never confuses them:

| | bus joints | policy joints |
|---|---|---|
| defined by | `obs/bus_map.h`, hand-written: 17, bus index *b* = joint `kBusJointNames[b]`, servo `kBusServoId[b]` (not *b* + 1) | `obs/obs_spec.h`, generated from the deployed run: `kNumJoints`, sim actuator order |
| sized by it | the calibration blob, the envelope, `pose`/`home`/`ping`/`volt`, the gain check, the SYNC READ and WRITE, the telemetry joint block and `servo_err`, the SIL arrays | the observation, the action, the shaper, the takeover ramp, `obsdump` |
| mapping | `obs::policyToBus(j)` / `obs::busToPolicy(b)`, checked at compile time: every policy joint is a bus joint with the same name and servo | |

While armed, `ctrl` SYNC READs every fitted servo (the list is taken from
the calibration at the arm handover), feeds the policy its joints, and in
the SYNC WRITE sends the policy's targets plus a **hold** for every fitted
servo the policy does not drive:

- a servo the deployed run itself holds -- the robot's runs hold the neck
  at 0 and the arms at their walking pose (`obs_spec.h` `kHeldServoId` /
  `kHeldTarget`, generated from the run's `held_joints`) -- is driven from
  its takeover position to that trained target along the takeover ramp, then
  held there (clamped to the mechanical envelope);
- any other fitted servo (the neck and arms under a legs-only policy that does
  not hold them) stays at its measured takeover position.

A held servo that has not answered since the arm is left off the frame
rather than sent a guess. The SIL library mirrors the hold without the ramp
(its non-policy slots hold the trained target, or what they sensed on the
first tick after a reset).

`pose` takes either 17 targets in servo-ID order or the policy's joints in
policy order (the other servos are left alone);
targets for servos that are not fitted are ignored.

### 5.9 A get-up around a recorded reference

A get-up run trained with `rise_ref_residual` does not command joint angles. Its
action is a small correction on a recorded get-up:

```
target(t) = clip(reference(t) + residual × clip(action, ±1), stops)
```

`tools/gen_obs_spec.py` writes the recording into the profile as
`obs/rise_ref.h` (joint angles and torso attitude, one frame per control tick)
and `components/getup` plays it. The recording, its timing, the frame a start
on the front begins at and the residual are all the run's own; the firmware
source names none of them. Two profiles are built this way: `v6ar` and
`v6arkneel`, whose recording folds the hips over bent knees first
([the record](design-v6/2026-12-31-kneel-getup-firmware.md)). The rest of the
tick, from the shaper on, is the ordinary one. A build without that header
compiles none of this. What differs from the other policies:

- **Start.** The get-up starts at the tick torque comes on: at frame 0 lying on
  the back, or at the frame where the recording lies face down, lying on the
  front. "Lying" is the chest within 30° of straight up or down. From any other
  pose the arm is refused before torque (`GET-UP refused`, `DISARMED_STOP`). A
  limp ends the get-up; the next engage starts one afresh.
- **Phase.** The policy reads its progress in command channel 5. The firmware
  makes it, frame / frames, and it goes to 1 once the robot stands. The link's
  command is ignored.
- **Heading.** The policy was trained on the torso's z axis in the world frame.
  The usual yaw-stripped `up` (§3, "The IMU") equals that only within 90° of
  upright, and a get-up goes past it. So the heading is measured once, at the
  start, and `up` is the raw vector turned into the trained start's heading.
- **Standing.** `up_z` > 0.9 for 25 ticks in a row, at a frame where the
  recording's pelvis is at standing height (the robot cannot measure its own).

**Its guard.** Until the robot stands, three rules replace the fall guard. Any
one ends the run exactly as a fall does (limp, `DISARMED_FALL`, the bench
guard's pick-up rule), and the console says which (`GET-UP: ...`):

| rule | limit |
|---|---|
| off the reference | gravity's direction in the torso more than 45° from the recording's at this frame, for 1 s without a break |
| not up | not standing 2 s after the last frame |
| joints not following | 4 or more policy joints at once more than 30° from the goals written on the tick before, for 1 s without a break |

The third is for a robot that has lost its torque while it lies as the
recording does: its attitude then fits, but its joints no longer move with the
goals. It uses the positions the tick has just read, so it costs no bus time. It
needs several joints, so that one dead servo or one joint held by the floor
does not end a get-up that may still stand. A joint that does not answer is
judged on its last reading for 200 ms and counts as off its goal after that:
lost feedback ends the get-up, it never hides a failure.

Once it stands, the fall guard applies. The flail guard applies from the
last frame on, and compares against the recording's last pose, not the walking
stand. Evidence and margins:
[the record](design-v6/2026-12-29-getup-firmware.md).

### 5.10 A walk around the walking reference

A walking run trained with `walk_ref_residual` corrects a walking controller:

```
target(t) = clip(controller(command, phase, sensors) + scale × clip(action, ±1), stops)
```

`components/walkref` is that controller (`analytic7`), and `walkref::Player` runs it for one policy. The scale is
0.05 rad on hip pitch, knee and ankle, 0.15 rad on the other joints. The rest of the tick, from the shaper on, is
the ordinary one. `tools/gen_obs_spec.py` writes `obs/walk_ref.h` into the profile of such a run; a build
without that header compiles none of this. `make deploy` accepts a run only if every setting of its reference is
the one played here (`WALK_REF` in `tools/policy_profile.py`).

- **Clock.** The policy and the controller both get the phase from before this tick's advance, as in training. The
  build boots with the run's shaper rate and with the clock coasting to rest at a stand.
- **Inputs.** The command the policy observes, the IMU's `up` (heading removed) and gyro, both shoulder encoders
  (an arm pushed off its rest is a wall), and the leg servos' goal less reading (the stand calibration). A
  shoulder that has not answered for 10 ticks turns the wall reaction off; a missing leg reply holds the
  calibration for that tick. The range reading is always "nothing near": no sensor is fitted.
- **Start.** During the takeover ramp the controller stands, and shoulders and calibration are ignored. The
  command then stays 0 for 1.2 s more. An arm or a limp starts everything afresh, ramp included.
- **Stop.** Command 0: the controller finishes its step and centres the sway, within about 0.9 s.
- **Wall reaction.** It backs off and turns away whatever the command says, and the heading hold lets go
  meanwhile.
- **Guards.** The fall and flail guards apply as for any walk. The flail guard's stand pose is the controller's own
  stand, and the pose counts only once the controller is standing. An E-stop, a soft stop and `home` work as
  before.

`walkref` on the USB console prints the state, `walkref time` the tick time, and `walkref zero on` (from the bench)
plays the controller without the policy's correction. Results and what the bench must check first:
[the record](design-v6/2026-12-30-walk-firmware.md).

## 6. Fitting the network

The training nets are (512, 256, 128): ~232 k parameters, ~930 KB of fp32.
That does not fit beside the application in the 1 MB app partition, and at
the measured forward-pass rate it would not fit the tick either. So the
deployed net is **distilled** to (128, 128): ~38 k parameters, ~150 KB,
7.2 ms per forward pass, resident in flash (§5.2).

Flash is not the constraint. `firmware/partitions.csv` gives the app 3 MB
of the 4 MB flash, with `nvs` and `phy_init` at the stock single-app offsets,
so the NVS calibration survives the table change. `idf.py -C firmware build`
gives a 1 012 832 B image (0xf7460) against the 0x300000 app partition: 68 %
free (2 132 896 B). A checkout whose gitignored `sdkconfig` predates the
table is refused at configure time with the fix (delete `firmware/sdkconfig`).
The distillation
(`sim/mjx/distill_student.py`, DAgger against the frozen teacher normaliser)
is described in [training.md](training.md) §9.

The referee gates the deployed artifact: the distilled net is scored on both
scorecard columns — the python referee and the SIL column through the
firmware's own code — before its headers are generated and flashed.

### 6.1 The forward-pass budget, and int8 for a wider net

The 2026-11-02 distillation study put most of the student-vs-teacher gap on
student width: on walk14 a (256, 256) student scores 62/160 and a
teacher-sized (512, 256, 128) one 69/160, against 37/160 for (128, 128)
(teacher 79). The question is what fits the 20 ms tick. On the robot
(2026-11-01, `stat`, 12 servos, the v6legs (128, 128) float net) the tick is
servo read 3.55 ms, IMU 0.02, obs 0.04, **net 7.8**, write 0.09, other
0.6: worst 13.2 ms. Everything but the net is ~5.4 ms, so the net may take
about 14 ms and still leave the tick ~1 ms of margin, and the wider the net
the less of that is left.

**Where the 7.8 ms goes.** The weights are `constexpr` in flash `.rodata`,
read through the 32 KB flash cache, and the 162 KB (128, 128) net is five
times that cache: every tick streams all of it over QIO SPI at 80 MHz
(40 MB/s raw, ~1.1 µs per 32-byte cache line). The float inner loop
(`lsi, lsi, madd.s, ssi`, 6 instructions per MAC in a zero-overhead loop)
is ~6–10 cycles per MAC, 1.0–1.7 ms for 40 576 MACs, and swish through
libm's `expf` (a call chain through `__ieee754_expf`, `finitef` and
`__divsf3`) ~200 cycles a unit, 0.2 ms. The remaining ~6 ms is the flash
stream: **~37 µs per KB of weights** (36–40), a number every option below
inherits. Weights cannot sit in RAM instead: static DRAM is 89 % used (the
`.bss` is 136 KB) and the robot reports ~105 KB of free heap with WiFi up.

**The options for a (256, 256) or (192, 192) net**, in ms per forward pass at
240 MHz (estimates from the generated code and the flash rate above;
`nettime` measures them, see below):

| net | storage, kernel | weight bytes | flash stream | compute + act. | **net** | worst tick |
|---|---|---|---|---|---|---|
| (128, 128) | float, flash (as deployed) | 162 KB | ~6.1 | 1.3–2.0 | **7.8 measured** | 13.2 measured |
| (128, 128) | int8, MAC16, flash | 39 KB | 1.5 | 0.5 | **~2.0** | ~7.4 |
| (128, 128) | int8, MAC16, RAM (fits the boot budget) | 39 KB | 0 | 0.5 | **~0.6** | ~6.0 |
| (192, 192) | float, flash | 286 KB | 10.6 | 2.6 | **~13** | ~18.5 |
| (192, 192) | int8, MAC16, flash | 71 KB | 2.6 | 0.9 | **~3.6** | ~9.0 |
| (256, 256) | float, flash | 445 KB | 16.5 | 4.2 | **~21** | > 20: does not fit |
| (256, 256) | float, rows split over both cores | 445 KB | 16.5 (one SPI bus) | 2.1 | **~19** | does not fit |
| (256, 256) | int16 weights, MAC16 `mula.dd` (1 cycle/MAC), flash | 218 KB | 8.1 | 0.7 | **~9** | ~14.5 |
| (256, 256) | **int8, C kernel, flash** | 109 KB | 4.0 | 3.1 | **~7.1** | ~12.5 |
| (256, 256) | **int8, MAC16, flash** | 109 KB | 4.0 | 1.4 | **~5.4** | **~10.8** |
| (256, 256) | int8, MAC16, all in RAM (needs ~109 KB of heap) | 109 KB | 0 | 1.4 | **~1.4** | ~6.8 |

Splitting rows across the cores does not help the float net: both cores'
caches fill over the one SPI flash bus, so the stream does not parallelise.
It would also put the control tick at the mercy of core 0, where WiFi's
interrupts and tasks take hundreds of microseconds at a time, and it would
cost three cross-core barriers per tick. ESP-NN's optimised kernels are for
the S3's SIMD; on the classic ESP32 it falls back to plain C. ESP-DSP's
`dotprod_s16` uses the same MAC16 unit as the kernel below but needs int16
weights. **int8 weights in flash, MAC16 kernel** is the one option that fits
a (256, 256) net with margin and needs no RAM: ~5.4 ms against 7.8 today, so
the wider net makes the tick *faster*.

**The int8 arithmetic** (`policy/q8.h`, `q8.cpp`, `q8_mac16.S`; numpy mirror
`tools/policy_q8.py`):

- Weights are int8 with one float scale per output channel, stored
  **output-major** (row j is output j, zero-padded to a multiple of 4
  inputs), so each output is one dot product. Activations are int16, scaled
  per tensor at run time from their max |x| (the int16 step loses <2e-4 of
  action; the weights are where the error is). The integer sum is exact in
  int32. Then y = acc · (s_x · s_j) + b_j and a polynomial swish
  (`swishFast`: e^z by 2^n · 2^f with a degree-6 polynomial, ~1e-6 from
  brax's swish, and about a fifth of `expf`'s cost).
- The **MAC16 kernel** (`q8RowsMac16`, in IRAM) splits each word of four
  int8 weights with one shift and two masks into int16 halves holding
  w << 8, and feeds four `mula.da` multiply-accumulates. Two of them also
  load the next activation words, so the loop is 9 instructions per 4 MACs,
  ~2.3 cycles per MAC. The 40-bit accumulator holds 256 · sum exactly for
  inputs up to 512 wide. The C kernel (`q8RowsC`, 22 instructions per 4
  MACs) computes the same integers.
- Every float step is one IEEE operation in a fixed order, and `q8.cpp`
  builds with `-ffp-contract=off`. So the robot, the host build (SIL) and
  the numpy mirror agree to the bit, up to the final `tanhf`; the host test
  holds the golden vectors to 2e-6.
- **Rounding.** Plain round-to-nearest int8 costs the walk14 (256, 256)
  student ~0.007 rms / 0.06 max in action on its own rollouts. The
  generator therefore rounds with **GPTQ** error feedback: each kernel's
  inputs are rounded in turn and the error is folded into the inputs not yet
  rounded, weighted by the layer's input covariance on CPU-plant rollouts of
  the float net. That is about half the error, with the same format at run
  time: 0.004 rms, 0.03–0.07 max. Frozen channels, which never move in
  calibration, are rounded first and handed nobody's error. No retraining
  or GPU is needed. Quantization-aware fine-tuning is the next step if a
  deployed int8 net ever needs the last 0.004.

**Boot.** `policy::init()` (from `app_main`, before the control task) copies
int8 layers into internal RAM, largest first, while they fit the free heap
minus a 64 KB reserve for WiFi's dynamic buffers. Today that is the small
head, or the first layer when the heap allows; the rest streams from flash,
with the same arithmetic. It then runs the generator's self-test case
(`kSelfTestObs` → `kSelfTestAction`): the C path must reproduce numpy's
action to 1e-4 or `run` refuses, and the MAC16 path must reproduce the C
path **to the bit** or `forward()` stays on C. The MAC16 instruction
semantics are pinned on the host only by an instruction-level emulation in
`test_policy`; the silicon is checked here, on every boot. `stat` prints the
result on its `net:` line.

**Measuring it on the robot: `nettime [n]`** (benched; ~2 s at n = 20). It
runs on core 1 below the control task and prints min / median / max µs for
every way this image can run its net:

- an int8 image: as run (the boot placement and kernel), C from flash,
  MAC16 from flash, MAC16 with every layer the heap allows in RAM, then each
  layer's kernel alone from flash and from RAM. The last pair is the flash
  cost per KB directly.
- a float image: as run, the same net with its weights copied to RAM as far
  as the heap allows, and the net quantized to int8 on the spot with plain
  rounding (`policy::quantizeDense`; for timing, not accuracy), with the C
  and MAC16 kernels.
- both: 512 swish units through `expf` and through `swishFast`.

`stat` then gives the armed number (`net`) and the worst tick.

The profile **`v6legs256`** carries the walk16_act (256, 256) student
`robot_legs_walk16_act_s256r24` as an int8 net, a deploy candidate. Until
2026-11-02 it carried the walk14 (256, 256) student as a test net, which gave
the budget above (on the robot, `nettime 50`: 6.29 ms median, 6.6 ms max, MAC16, 1 of 3 layers in RAM); the timing does not depend on the weights. Its SIL golden
(brax float vs firmware int8) holds to 0.08 (worst 0.049 at GPTQ damping 0.1;
the walk14 net's was 0.066). The closed-loop
SIL scorecard, float vs int8 through the firmware stack, is recorded in
[design-v6/2026-11-02-esp32-int8-policy.md](design-v6/2026-11-02-esp32-int8-policy.md).

## 7. Test and deploy (host first, hardware last)

- **Host tests.** The pure modules compile on the host with the firmware's
  warnings plus `-Wshadow -Wconversion -Wsign-conversion`, under ASan/UBSan:
  `make -C firmware/host test`. The protocol vectors are generated by running
  `link/protocol.py`; the obs vectors are real `walker_env._obs()` frames; the
  policy vectors are numpy forward passes of the deployed weights. The target
  for the policy is 1e-6 against the golden vectors; the test allows 2e-6,
  because float32 accumulation order differs from numpy's over a 147-wide
  dot product. `main/cal_store.cpp` and `main/obs_dump.cpp` keep their
  ESP-IDF calls behind `#ifdef ESP_PLATFORM` or out of the file so their
  logic is covered too.
- **SIL.** The same component sources are linked into `libctrl_sil` and run
  against the CPU plant, scored by the same referee
  ([sil-harness.md](sil-harness.md)).
- **Deploy.** `make deploy RUN=<run>` puts one run's inputs in
  `firmware/deployed/`; `make policy` generates `obs_spec.h`, `weights.h` and
  `cmd_envelope.h` (and their vectors) together from them, into
  `build/policy/<set>/`. Then `make host`, `make firmware`, flash. The path
  from a trained run to the flash is [training.md](training.md) §9.
- **On the robot**: bring-up order and checks are
  [bringup.md](bringup.md).

### 7.1 `obsdump`: the observation off the armed robot

SIL covers every layer from `obs::Inputs` to the servo write. What it cannot
supply is the numbers the real sensors put into `obs::Inputs`; a
degrees-for-radians error, a sign flip, a swapped IMU axis and a permuted
joint all look the same from outside. `obsdump` measures them.

- `main/obs_dump.h` publishes, once per tick while enabled, one record: the
  tick, the raw `obs::Inputs` (q, dq, up, gyro, phase, cmd) and the
  assembled 49-float frame. The raw half catches sensor and unit faults; the
  frame half catches assembler faults.
- It is double-buffered with a sequence counter (§4) and published **last**
  in the tick, after the servos have their targets. Off, it costs one relaxed
  load; on, ~350 bytes of copy, which lands in `us_other`.
- Armed only. Benched, the loop reads no servos and assembles nothing, so
  `obsdump on` refuses and says so.
- Output is text on the tether beside the binary telemetry: `OBSHDR,…` once,
  then `OBS,<tick>,…` at 5 Hz. Housekeeping writes both, so a record is
  never split, and host tools find records by their `OBS,` tag. Column names
  come from the generated obs spec.
- `tools/obs_capture.py` drives it and writes `captures/obs_<ts>.csv` with
  per-channel statistics; `--compare A.csv B.csv` prints per-channel RMS
  ratios, where ~57.3 means degrees where radians belong and 0 on one side a
  channel that never reaches the observation. `sim/sil_twin.py --obs-csv`
  writes the sim side in the same format.
- `obsfreeze [none|up|gyro|imu|dq|gain=k]` pins parts of the observation at
  nominal (or scales the gyro) while the beacon and the guards keep the real
  values; it does not persist.
- `firmware/host/test_obsdump.cpp` covers the double buffer and the CSV
  writer.

## 8. Open questions

- **Velocity source.** The loop feeds register 58; a filtered finite
  difference is computed beside it (`obs::VelocityEstimator`), so the switch
  is one branch in `ctrl_task.cpp`. A bench check put the reported/differenced
  slope at 0.69: a scale question, not a unit error. The sim uses true
  `qvel`; decide in sys-ID and match the sim's randomisation to whichever
  ships.
- **Gait base frequency.** Fixed per policy (`kGaitFreqHz`), speed-scaled
  (§5.1). A commanded frequency is not on the wire.
- **The INA219 on the robot.** Its reading against a meter at the pack and
  against register 62, benched and under load, is not measured yet; nor is
  how far the Pi's load sags `VIN` below the pack. `batt pack off` takes it
  out of the guard if it misreads.
- **Telemetry gaps.** The firmware does not estimate `vx_est`/`wz_est` (it
  sends 0).
- **Idle torque-off** while standing still is not implemented. Powered
  friction measures 0.235 N·m (8 % of stall at 200 steps/s), a lower bound on
  unpowered backdrive; `home` already ends with torque released and friction
  holding the stand.
- **What the 17-joint port still needs** (issue #81):
  - the owner's sign-off on the ID map (#77) -- the bus map is compiled in
    as proposed;
  - a 17-servo `pose` and `home` on the bench, and the 17-servo SYNC READ
    time from `stat`;
  - every direction sign, measured on the robot;
  - a trained policy that drives the arms, on the robot (#370). The deploy
    chain handles one: `make deploy RUN=<run> POLICY=v6arkneel` generates its 16
    policy joints (the legs, then `L_shoulder, L_elbow, R_shoulder, R_elbow`
    on servos 16, 17, 14, 15), frame 67, network input 201, action 16, the
    held neck, and SIL widths 16/201; the host suite and the SIL library
    build and pass on it. Its (128, 128) float net is 46 k MACs, ~8.9 ms at
    the rate measured in §6.1; with the 17-servo read (~4.8 ms, not
    measured) the worst tick comes to ~15.6 ms of the 20. The profile
    carries the kneeling get-up `robot_getup_x10k_kneel_z_s1_s128r24an3`
    (§5.9), the first to go on the robot; `v6ar` keeps the older motion as the
    fallback. Neither has run there. The arms' calibration and envelope rows
    are in the plant's frame, which the policy commands, and `home` folds
    the arms to their home angle (`main/home_pose.h`; #368), so
    `mech_envelope.h` accepts the arm policy range. What still keeps an arm
    policy off the robot:
    - **the shoulders' encoder** (the robot's calibration): the 290 deg
      shoulder policy range fits the encoder only with the zero off-centre,
      and the shoulders' home angle is an estimate (servo-map.md §3.2).
    The forward get-up stands up in the SIL all the same
    ([training.md](training.md) §9);
  - the Plan B gain values (#73) in `main/servo_gains.h`;
  - the bench tools in `tools/` that hard-code the prototype's calibration.
