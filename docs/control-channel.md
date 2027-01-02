# Wireless command channel

*The link between a laptop console and the robot. `link/protocol.py` is the
reference implementation; `firmware/components/linkproto` is its byte-exact
C++ port, diffed against golden vectors the Python generates
(`tools/gen_protocol_vectors.py`). Tests: `tests/test_protocol.py`,
`firmware/host/test_protocol.cpp`, and the console end-to-end tests
`tests/test_tui_e2e.py` and `tests/test_gui_e2e.py`. How the firmware runs
it: [firmware-design.md](firmware-design.md). The robot drawn from its own
telemetry: [mirror-mode.md](mirror-mode.md).*

The USB-C tether stays for flashing and bench work; running the robot does
not need it.

## The idea: the radio carries intent, not the control loop

The 50 Hz policy loop runs on the ESP32, beside the servo bus. The radio
carries only the operator's intent — the command vector
`walker_env.set_command()` takes (`vx`, `wz`, optionally `vy`, crouch, lift
and foot offsets) — at 20 Hz.

- **A lost packet costs staleness, never a bad joint angle.** The worst a
  dropped frame does is leave the robot tracking the previous intent for
  another 50 ms.
- **The failsafe is a trained behaviour, not an emergency pose.** A stale
  link decays to the zero command, and training draws that stand command a
  fixed share of the time (`cmd_stand_prob`, default 0.3). Losing the radio
  puts the robot in its most-practised state.
- **Bandwidth is a non-issue**: 14 B at 20 Hz is 2.2 kbit/s.

## Wire format

Little-endian (ESP32 and host are both LE). **Identical framing over UDP and
UART0**: one encoder, both paths. On UART0 (the USB tether, and the 40-pin
header's `P_TX`/`P_RX`, where the Pi's `bipedd` connects) the frames share the
line with CLI text; [On UART0](#on-uart0) says how each side separates them.

**Command**, console → robot, UDP port 4210, 20 Hz, 14 B or 24 B:

| off | size | field | notes |
|---|---|---|---|
| 0 | 2 | magic | `"BM"` |
| 2 | 1 | version | 2 |
| 3 | 1 | flags | below |
| 4 | 4 | seq | u32, monotonic per sender |
| 8 | 2 | vx | i16 mm/s, body-frame forward |
| 10 | 2 | wz | i16 mrad/s, yaw rate |
| 12 | 10 | vy, crouch, lift, foot_dx, foot_dz | 5 × i16 milli-units, **24 B frame only** |
| last | 2 | crc16 | CRC-16/CCITT-FALSE over everything before it |

Length selects the layout. A 14 B frame decodes with the extra channels at
their trained defaults (0, 1.0, 0, 0, 0), and senders emit the 24 B frame
only when an extra is off its default. Both paths take both lengths.

| bit | flag | meaning |
|---|---|---|
| 0 | `ENABLE` | 0 = stand still whatever the channels say |
| 1 | `ESTOP` | latching torque release |
| 2 | `ARM` | the operator wants the loop armed; the robot acts on its edges |
| 3 | `POSE` | beacon joint angles too (a level) |
| 4 | `HOME` | reset the servos to the stand (rising edge) |
| 5 | `ATT` | beacon the torso up vector too (a level) |
| 6 | `STOP` | operator stop, out of band ([below](#operator-stop-out-of-band)): with `ESTOP` hard (torque off), without soft (hold) |
| 7 | `PWR` | beacon the power block too (a level); the last free bit |

**Telemetry**, robot → the last console that commanded it, UDP port 4211,
10 Hz:

| off | size | field | notes |
|---|---|---|---|
| 0 | 2 | magic | `"BT"` |
| 2 | 1 | version | 2 |
| 3 | 1 | state | `LinkState`, wire value below |
| 4 | 4 | seq_echo | u32, the last command seq applied; the [bench diagnostic](#saying-why-the-bench-diagnostic) while `BENCH` |
| 8 | 2 | vbat | u16 mV, pack voltage off the servos (register 62): every armed tick; benched, once a second from one fitted servo (`cli.cpp benchVbatTick`) and on each bench flight-recorder read. 0 until a servo has answered |
| 10 | 2 | up_z | i16 milli; torso up-vector z, 1.0 = upright |
| 12 | 2 | vx_est | i16 mm/s; the firmware does not estimate it and sends 0 |
| 14 | 2 | wz_est | i16 mrad/s; likewise 0 |
| 16 | 4 | servo_err | u32, bit *b* = bus joint *b* (`obs/bus_map.h` order; servo `kBusServoId[b]`) faulted (no reply, or a status flag); only servos fitted in the calibration set a bit |
| 20 | 1 | loop_late_pct | % of control ticks over 20 ms |
| 21 | 8 | t_us | u64 µs since the Unix epoch, UTC, robot clock; **0 = not synced** |
| 29 | 34 | joints | 17 × i16 milli-rad, one per bus servo in servo-ID order (`JOINT_NAMES`); 0 for a servo the robot does not carry; **only when asked with `POSE`** |
| next | 4 | up_x, up_y | 2 × i16 milli; **only when asked with `ATT`** |
| next | 6 | power | the [power block](#the-power-block); **only when asked with `PWR`** |
| last | 2 | crc16 | over everything before it |

Eight lengths: 31 base, 35 + attitude, 65 + joints, 69 + both, and each of
them + 6 with the power block (37, 41, 71, 75). Every block has a fixed size,
so the length alone selects the layout. On UART0 the beacon depends on whether
a commander is on the line ([On UART0](#on-uart0)).

### The power block

The battery's state, independent of the servo bus (issue #109). `vbat` in the
base block is the servos' register 62, which is 0 with the servos unpowered
(power lite's rail off) and goes blind with the bus; this block is not.

| off | size | field | notes |
|---|---|---|---|
| +0 | 2 | pack_mv | u16 mV, the pack from the General Driver's INA219 (0x42, the bus voltage at `VIN`: [wiring.md](wiring.md#what-the-ina219-measures)), read at 10 Hz in both modes; **0 = no reading** (no chip, stale for 1 s, or USB power, where it reads near 0 V) |
| +2 | 1 | batt | battguard's level: 0 ok, 1 warn, 2 landing, 3 safe (latched); [wiring.md](wiring.md#battery-protection) |
| +3 | 1 | flags | below |
| +4 | 2 | rail_mv | u16 mV, power lite's `RAIL_V` (SERVO+); 0 unless `LITE` and `RAIL_VALID` |

| bit | flag | meaning |
|---|---|---|
| 0 | `LITE` | a power-lite image: the bits below and `rail_mv` mean something |
| 1 | `SERVO_EN` | IO16 is high: the firmware asks for the servo rail |
| 2 | `ESTOP` | `ESTOP_N` (IO4) reads stop: pressed, unplugged, or not yet seen low |
| 3 | `ESTOP_LATCHED` | the E-stop latch stands ([power lite](../pcb/power-lite/README.md#the-firmware)) |
| 4 | `RAIL_VALID` | `rail_mv` is a reading |
| 5 | `GUARD_PACK` | battguard is taking `pack_mv` this tick, as well as the servos |

The consoles (`bimo_tui`, `bimo_gui`) always ask for it and print one line
(`bimo::powerText`): `pack 11.84 V  batt ok`, and on power lite the rail.

### The leg-odometry pose

A board built with `LEG_ODOM=1` ([the record](design-v6/2026-12-20-leg-odometry-on-board.md)) sends its planar pose
in a frame of its own behind each beacon, 10 Hz, to the same commander. 32 B:

| off | size | field | notes |
|---|---|---|---|
| 0 | 2 | magic | `"BO"` |
| 2 | 1 | version | 2, the link's |
| 3 | 1 | flags | bit 0 `VALID`; the others are sent 0 and ignored |
| 4 | 4 | epoch | u32. Another value = the pose restarted from (0, 0, 0): `stat odom reset` adds 1, a restart of the board draws a new random one (the flight record's `boot_id`) |
| 8 | 8 | t_us | u64 µs since the Unix epoch, UTC: when the servos behind this pose were read; **0 = not synced** |
| 16 | 2 | age_ms | u16, that reading's age when the frame was built; 65535 = that or more |
| 18 | 4 | x | i32 µm |
| 22 | 4 | y | i32 µm |
| 26 | 4 | yaw | i32 µrad, + = turned left, **not wrapped** |
| 30 | 2 | crc16 | over everything before it |

- **The frame of reference** is the floor as the torso stood at the epoch's first reading: x forward, y left. The pose
  is the torso's. It drifts, and nothing corrects it.
- **No pose is never a zero pose.** Without `VALID` (no usable reading yet in this epoch) `decode_leg_pose` gives
  x, y, yaw as `None` and `decodeLegPose` as NaN. A board without the option sends no such frame at all.
- **Valid is not fresh.** The pose holds, and `age_ms` grows, while the board reads no servos (benched with `rec` off)
  or cannot use what it reads (a silent leg servo, no IMU). Check the age before steering on it. `imu bias`, `mount`
  and `reinit` turn the yaw without a new epoch: reset the odometry after them.
- **Why its own frame.** A telemetry block has to be asked for (below), and the command's flag byte is full. A
  datagram with another magic needs no asking: a client that does not know it refuses it and reads every beacon as
  before (an older console counts it as `bad`). So the command is unchanged.
- **On UART0 it waits for `stat odom tether on`** (RAM only, off at boot; it goes to a commander only). There a reader
  that does not know the frame takes its bytes for the board's text, and an older `bipedd` would put them on the bus
  ten times a second.

`protocol.decode_from_robot` reads either kind of datagram. `commander.py` and `arm_script.py` print the pose and
relay it to a watcher; the C++ consoles relay and count it but do not draw it; `bipedd` counts it and logs its epochs.

The rules behind the format:

- **Fixed-point milli-units**, not float32, so the frame is byte-identical
  from Python and C.
- **A CRC although UDP checksums**: it rejects stray traffic on an open port
  and covers UART0, which has no checksum at all.
  `crc16_ccitt(b"123456789") == 0x29B1`, the standard check value, so a C
  port can be diffed against a number rather than against "whatever Python
  said".
- **Telemetry blocks are requested, never volunteered** (`POSE`, `ATT`, `PWR`). The
  robot is the sender and every client rejects a length it does not know, so
  an unrequested new length would blind every console at once. A client that
  asks is by construction one that can read the answer.
- **The timestamp is the one exception**: it is on every frame, because its
  value is that any frame from any console can be laid against a video.
- **The joint block and `servo_err` cover the robot's bus, not the policy.**
  They carry all 17 servos (`firmware/components/obs/include/obs/bus_map.h`,
  [servo-map.md](servo-map.md) §2.1) whatever the compiled policy drives; a
  consumer maps the angles by name. The firmware static-asserts
  `linkproto::kNumJoints` against the bus map, and a change to the bus
  changes `JOINT_NAMES` in `link/protocol.py` first.
- **A change the length cannot express bumps the version, in both
  directions.** Version 2 widened `servo_err` from one byte to a u32 and the
  joint block from the prototype's 10 policy joints to the 17 bus servos:
  the base block itself changed. A version-1 frame of either kind is refused
  (`kBadVersion`), so an old console and a new robot refuse each other
  outright instead of one driving blind. Consoles and firmware from one tree
  always agree; a robot flashed before the bump needs a reflash before a
  console from this tree can command it.

## Link states (the failsafe)

![Link-state filmstrip](control-channel-failsafe.png)

*Sim over real UDP, a trained policy, commander killed mid-stride. The stripe
is the watchdog's per-frame state: amber `STAND` (armed, no commander yet) →
green `LIVE` (walking under command) → amber `STAND` (radio dead, decayed to
the stand) → red `RELAX` (torque released; a straight-legged robot stays up,
which is why RELAX is verified by torque, not by eye).*

`link/protocol.py:Watchdog` is the reference. It takes its clock as an
argument, so link loss is tested exactly rather than slept through.

| state | wire | entered when | robot does |
|---|---|---|---|
| `LIVE` | 0 | a valid frame less than 250 ms ago | track the command |
| `STAND` | 1 | no valid frame for 250 ms, or none yet since arming | command decays to the trained stand |
| `RELAX` | 2 | no valid frame for 5 s | torque off |
| `ESTOP` | 3 | the `ESTOP` flag | torque off, latched |
| `VLAND` | 4 | pack ≤ 9.9 V for 0.5 s | stop travelling, crouch down under control |
| `VSAFE` | 5 | 1.5 s after `VLAND` | torque off, latched until `batt reset` or a power cycle |
| `FALLEN` | 6 | torso past 45 deg (`up_z` < 0.707) for 200 ms, armed | torque off; the run ends and the loop benches |
| `BENCH` | 7 | boot, an `ARM` 1→0 edge, a fall, a flail-guard trip, an operator `STOP`, a home, or the tethered `bench` | the CLI owns the bus; the link commands nothing |

The first four describe the link. The rest are decided by the robot and
appended to the enum, so existing states keep their encoding. The pack
states outrank everything and no command clears them; `FALLEN` outranks the
link states. Details of the pack guard: [firmware-design.md](firmware-design.md)
§5.6 and [wiring.md](wiring.md).

One line of reason per rule:

- **250 ms** is 5 missed frames at 20 Hz: an ordinary WiFi hiccup is
  invisible, a runaway is brief.
- **5 s → `RELAX`**: holding a stand forever on a dead link heats the
  servos and drains the pack for a pose nobody wants; limp is the right
  state for an unattended robot.
- **An armed loop that has heard no frame is `STAND`, not `RELAX`**: a robot
  armed on its feet with no commander yet should stand, not fold.
- **E-stop clears only through a frame with `ENABLE` off**, so a released
  dead-man cannot re-arm straight into motion. Every arm also starts a fresh
  watchdog.
- **Stale and reordered frames are dropped by sequence number and do not pet
  the watchdog**; otherwise a reordered burst could hold the robot `LIVE` on
  a command from the past. A backwards jump of more than 1000 means the
  sender restarted, and the watchdog resyncs to it.
- **`FALLEN` ends the run.** Past 45 deg of torso tilt for 200 ms
  (`components/fallguard`; tighter than the sim's own `fall_up_z` = 0.4,
  66 deg, which stays the training episode end) holding torque only grinds
  the servos against the floor. Nothing re-arms by itself: re-arming is a
  fresh `ARM` edge or `run`, by someone looking at the robot. The trip
  benches the loop on the same tick, so on the wire a fall reads as `BENCH`
  with `DISARMED_FALL` in the diagnostic byte. Once the robot
  is benched, the bench fall guard holds the latch and, when the robot is
  picked up (upright < 25 deg and still for 1 s), runs a slow `home` that
  ends with torque released.
- **A misbehaving policy ends the run holding.** The armed loop's flail guard
  (`components/flailguard`: targets far from the stand at a stand command,
  the torso thrashing or past 20 deg, the targets chattering) freezes every
  servo where it is with torque on and benches without the usual release
  (`DISARMED_FLAIL`); the bench homes the robot once it is upright and still.
  **Except during a walk** (since 2026-11-05, `flailguard::WalkRecovery`):
  a trip within 2 s of a walk or step command does not hold. The policy keeps
  running, which keeps its IMU feedback, and its command goes to the stand
  over 300 ms, latched for the rest of the run. The guard pauses 2 s, then
  judges the stand afresh, and a second trip holds. On 11-05 a hold mid-stride
  froze the robot into a fall. In sim the hold turned 104 of 114 tripped
  strides into falls, against 0 for the stand.
  Limp stays the fall guard's answer, past 45 deg. [firmware-design.md](firmware-design.md),
  "Flail guard".
- **The real E-stop is the inline battery switch.** No flag that has to
  arrive over a radio can be a safety guarantee.

### Operator stop, out of band

`STOP` (bit 6) is the stop button's flag (`tools/estop.py`), not a
commander's. The robot acts on a `STOP` frame the moment it is decoded, in
every mode, and **never feeds it to the `ARM`/`HOME` latches or the
watchdog**:

- **with `ESTOP`, hard**: armed, torque is released on the next control tick
  (≤ 20 ms) and the run ends (`DISARMED_STOP`); benched, any bench motion
  (pose stream, balance, home) stops and torque is released;
- **without, soft**: armed, the policy stops, every servo holds its present
  position with torque on, the run ends (`DISARMED_STOP`) and the bench homes
  the robot once it is upright and still, exactly as after a flail-guard
  trip (or lets it go limp, `DISARMED_FALL`, if the IMU goes silent first); benched, bench motion stops where it is.

Benched, a stop leaves the reported verdict as it was, except during a servo
reset: the reset ends where it is with no readback, so the robot reports
`DISARMED_STOP` in place of `HOME_PENDING` (`linkproto::benchStopResult`),
and a soft stop pressed mid-slew confirms with torque still on.

Out of band is the point. A second sender's ordinary frames interleaved with
a running commander's would fight it: its `ARM` level against the
commander's makes bench and arm edges (each re-arm a fresh watchdog, so a
fresh run), its sequence numbers can be dropped as stale, and the
commander's next `ENABLE`-off frame clears a plain `ESTOP` latch. A frame
nobody else reads cannot be undone. Re-arming afterwards is a fresh `ARM`
edge or `run`. The flag is a level and idempotent, so the tool repeats it at
100 Hz for a second (the command mailbox is latest-wins).

Firmware that predates the bit ignores it. A hard stop therefore also sets
`ESTOP`, with `ARM` and `ENABLE` clear: the old watchdog latch releases
torque, and dropping `ARM` can only ever bench. A soft stop means nothing to
old firmware (a plain stand), so `tools/estop.py --soft` escalates to hard
when the beacon does not confirm it within 400 ms.

Measured against the sim twin with injected loss, walking at 20 Hz for 8 s:
30 % packet loss caused 0 dropouts to `STAND`, 60 % caused 5 and 85 %
caused 16 (the 0.6⁵-per-window prediction); even at 85 % the failure is a
brief stand. Killing the commander decays exactly as specified: `LIVE` →
`STAND` at +250 ms, `STAND` → `RELAX` at +5.0 s. `RELAX` is verified by
torque, not by watching: `tests/test_torque_release.py` asserts that a
released sim servo applies exactly 0 N·m.

## Arming over the link

The loop boots **benched**: the CLI owns the servo bus and nothing the link
sends moves the robot. `ARM` (bit 2) arms it over the radio;
`link/protocol.py:ArmLatch` is the reference (`linkproto::ArmLatch`).

- `ARM` is a **level** on the wire, held in every frame like `ENABLE`, but
  the robot acts on its **edges**: 0→1 is `run`, 1→0 is `bench` (torque off,
  bus back to the CLI).
- **The first frame from a sender never counts.** A robot that reboots under
  a console still holding `ARM=1` stays `BENCH` until that console
  deliberately re-arms; the console sees `BENCH` and says so.
- **There is one latch per robot**, fed every decoded frame in arrival order
  whoever sent it. A sender that never sets `ARM` (`link/commander.py`) makes
  no edge against a robot armed over the tether, but its `ARM=0` frames
  interleaved with an arming console's `ARM=1` frames make 1→0 edges and
  bench the robot. `link/arm_script.py` holds `ARM` itself.
- **Refused without an as-built calibration in NVS**, or with one that does not
  fit the body (`REFUSED_NO_CAL` below), and **refused unless
  every servo's position-loop gains read back as expected** (registers 21/22,
  read before every arm), the same gates as the typed `run`.
- The control loop only publishes the edge; the housekeeping task applies it
  through the same `cmdMode()` as the tethered `run`, between CLI lines, so a
  wireless arm never lands inside a bench-mode bus command.

## Saying why: the bench diagnostic

While the state is `BENCH`, `seq_echo` carries a diagnostic byte instead of
a sequence number: a benched loop applies no commands, so in exactly that
state the field has nothing to lose. There is no version bump and no length
change, so every console decodes every frame. (The alternatives are worse: a
new length or version is dropped by every existing decoder, which checks
both; overloading `servo_err` or `loop_late_pct` makes an older console show
a false fault.)

| bits | meaning |
|---|---|
| 0 | `RUN`: mode is run (0 = benched) |
| 1 | `CAL_OK`: the as-built calibration was loaded from NVS |
| 2–3 | reserved, sent 0 |
| 4–7 | `ArmResult` |

| `ArmResult` | meaning |
|---|---|
| 0 `NONE` | nothing has asked for a mode change yet |
| 1 `ACCEPTED` | the last request was honoured (arm or disarm) |
| 2 `REFUSED_NO_CAL` | arm refused: no as-built calibration in NVS, or it does not fit the body: a leg or neck joint's range crosses the encoder's seam, or it reads too far from home (`main/cal_guard.h`; the tether names it). Also set at boot when the stored one crosses the seam |
| 3 `DISARMED_FALL` | the fall latch tripped; run over |
| 4 `DISARMED_HOME` | a home request benched the loop; joints read back at their zeros |
| 5 `HOME_NO_CAL` | home refused, for the same two reasons |
| 6 `HOME_LOW_BATT` | home refused: the pack guard holds torque off |
| 7 `HOME_BUS_FAILED` | home failed: the servo bus did not accept it |
| 8 `HOME_PENDING` | home written, joints moving, readback not done |
| 9 `HOME_NOT_REACHED` | home failed: readback found joints off their zeros |
| 10 `REFUSED_GAINS` | arm refused: a servo's position-loop P/D (registers 21/22) is not its expected value, or did not read back ([servo-map.md §4](servo-map.md#4-registers)) |
| 11 `REFUSED_POLICY` | arm refused: the compiled-in net is a placeholder or an untrained test net, not a policy (a policy profile's, [training.md §9](training.md)) |
| 12 `DISARMED_FLAIL` | the flail guard stopped the policy; joints held stiff, run over, homes when upright and still |
| 13 `DISARMED_STOP` | an operator `STOP` ended the run (torque released, or held for a soft stop), or ended a servo reset on the bench |
| 14 `RAIL_DOWN` | power-lite images only: the servo rail is off and that is the answer. An arm or a reset refused (E-stop pressed or latched, a commander sending `ESTOP`, a rail fault), a run ended by the rail going (E-stop, rail fault, link loss, pack guard), or a home cut short by it; `stat` says which ([power lite](../pcb/power-lite/README.md)) |

The layout is **append-only**, like `LinkState`: reserved bits are sent zero
and ignored, the upper 24 bits of `seq_echo` are reserved zero, and a value a
client does not know reads *"reason unknown to this client (newer
firmware)"*, never an older reason. The operator-facing sentences
(`diag_reason` / `linkproto::diagReason`) are frozen in the golden vectors
beside the bytes, because the sentence is what the operator reads.

`bimo_tui` and `bimo_gui` draw the reason whenever the beacon says `BENCH`,
so an uncalibrated robot is diagnosable the moment a console opens;
`link/commander.py` appends it to its status line. `link/link_twin.py
--no-cal` emits it for tests.

## Reset the servos (`HOME`)

`HOME` (bit 4) is the consoles' **RESET SERVOS**: every joint to its
home angle, the standing pose with the arms folded. It is the one request honoured while the
robot is benched, fallen or E-stopped — the states in which every other
channel correctly refuses to move anything, and exactly the states a robot
on the floor is in. (On a power-lite image a commander's `ESTOP` press drops the
servo rail. A reset from a console that is still holding it works; only one sent
within 0.5 s of the press is refused with `RAIL_DOWN`.)

- **A rising edge, and the first frame from a sender never counts**, so a
  client that reboots with the bit set cannot move a robot nobody is
  watching.
- **It benches the loop first**, because the move is a bench-mode bus
  transaction, then homes. **It never arms**: re-arming stays a deliberate
  `ARM` edge.
- **Refused without calibration** (the defaults are 2048 on every joint, not
  a stand) and **refused while the pack guard holds torque off**. Targets are
  clamped to the mechanical envelope, and the move is slow: minimum-jerk,
  the longest joint at no more than 300 steps/s, 2.5–8 s, then each hip
  rolled 5° out and back to take up roll play.
- **It reports the verdict, not the intention**: `HOME_PENDING` while
  moving, then a readback of every joint (±12 ticks) and `DISARMED_HOME` or
  `HOME_NOT_REACHED`. Torque is then released; gear friction holds the stand.
- The console holds the `HOME` level for 8 frames (400 ms), so one dropped
  packet does not lose the request and the level falls again before the next
  press. If no home verdict arrives within 1.5 s, it says the robot's
  firmware may not know the request or the frames never arrived.
  `link_twin.py --deaf-home` plays that robot in `tests/test_gui_e2e.py`.

## Time on the wire

One time base, NTP, on both ends, so a video frame and a telemetry line can
be joined by subtraction.

- **The robot syncs itself.** `firmware/main/timesync.{h,cpp}` starts SNTP as
  soon as the WiFi link holds a DHCP lease. The server comes with the lease
  (DHCP option 42), with `pool.ntp.org` as the fallback; it polls every 30 s
  and skips the RFC 4330 startup delay. The board has no RTC, so time is 0
  until the first reply.
- **Every beacon carries `t_us`**; 0 means not synced. With joints, the stamp
  is the instant they were read (the middle of the bus read); otherwise it is
  the beacon's assembly time. Either way it is within one 20 ms tick of the
  values beside it.
- **Every video frame carries its capture time.** `tools/cam_record.sh`
  burns UTC into the picture to the millisecond and writes a `.pts` sidecar
  of one epoch-ms per frame; `tools/record_attempt.sh` records the cameras
  (`CAM_DEVICES`, default `/dev/video0`; `SONY=1` adds the A7 III through
  `tools/sony_record.sh`) and whether the host clock was NTP-synced. Webcam
  clips are 1280x720 MJPEG at 30 fps unless `SIZE`, `FPS` or `INPUT_FORMAT`
  say otherwise (the EMEET C960 does `SIZE=1920x1080`), and the recorder
  prints the size the driver actually gave.
- **Every log line carries both clocks.** `link/recorder.cpp` (`bimo_gui`'s
  JSONL in `hw_sessions/`) writes `utc` (host) on every record, `robot_utc`
  (from `t_us`, `null` when 0) and the joints on every beacon, and
  `host_clock` in its header. `link/arm_script.py` prints `utc=` and `robot=`
  on every line. `utc − robot_utc` is link latency plus the two clocks'
  disagreement.

Checking it:

1. Flash; on the tether, `wifi` until CONNECTED, then `ntp`: expect `synced`
   with a server from DHCP. `UNSYNCED` after a minute means the router hands
   out no option 42 and `pool.ntp.org` is unreachable from the robot's
   network.
2. `bimo_gui --host <robot>`: the session JSONL has `robot_utc` on every
   beacon (not `null`) and `"host_clock":"ntp"` in its header.
3. `tools/record_attempt.sh <name> ...`: `<name>_timing.txt` has
   `host_ntp_synced: yes` and `cam0_first_frame_epoch`.
4. Pick a beacon with a state change in `<name>_arm.log`, read its `utc=`,
   find the first sidecar line at or after it: the burned-in time on that
   frame agrees to the millisecond and the picture agrees with the state.

## The training envelope is part of the protocol

The policy was trained on a stand, or a walk inside a band per direction,
and nothing else. The bands come from the deployed run's `config.json` and
the env's defaults (`tools/gen_envelope.py`, [training.md §4](training.md)),
and are **generated**, never typed: `linkproto/cmd_envelope.h`
(`kVFwdMin`, `kVFwdMax`, `kVBackMin`, `kVBackMax`, `kVyMin`, `kVyMax`, `kWMax`,
`kCrouchMin`) and its Python twin `linkproto/cmd_envelope.py`, which
`protocol.py` reads, built by `make policy` (`make envelope` for just these)
into `build/policy/<set>/`, one set per policy profile (`make deploy RUN=...
[POLICY=<profile>]` changes a set). The profile `v6legs`, `v6legs256` and the deployed set
all carry the `walk16_act` students' envelope:

| channel | trained band | from |
|---|---|---|
| forward `vx` | 0.05 – 0.7 m/s | `cmd_v_range` (config.json) |
| backward `vx` | −0.4 – −0.15 m/s | `cmd_back_range` (env default; not in config.json) |
| lateral `vy` | ±(0.1 – 0.25) m/s | `cmd_vy_range` (env default) and the 0.1 floor of the sidestep draw |
| turn `wz` | ≤ 1.0 rad/s | `cmd_w_range` (config.json) |
| crouch | 1.0 only | `cmd_crouch_range` (config.json): no crouch was trained |

The band under a minimum — (0, `kVFwdMin`) forward, (0, `kVBackMin`)
backward, (0, `kVyMin`) sideways — is a hole in the distribution, not a slow
walk. So `clamp_to_envelope()` / `clamp_ext_to_envelope()` snap it to a stand,
**robot-side**, because the robot is what eats a bad command and not every
future sender is ours; a speed above a band's maximum is clamped to it, and
backward walks have a band of their own, not the forward one. A direction the
run never trained (a band generated as 0–0) is a stand. Turn-in-place
(`vx = 0, wz ≠ 0`) is trained, so the snap keeps `wz`. Lift (±1) and the foot
offsets (±0.05 m) are scripted rather than drawn and are fixed in
`protocol.py`. `sources.stick_to_speed()` and `stick_to_lateral()` (the gamepad's forward
and left-stick axes) map stick travel past the dead zone onto the band of
their direction (a light push is the band's minimum, full deflection its
maximum) for the same reason.
A run trained on the full command volume (`cmd_volume`) drew (vx, vy) inside
an ellipse, not a box, so its generated envelope also carries that ellipse
(`LINKPROTO_CMD_VOLUME`, `kVolFwd/Back/Lat`, `VOLUME` in the twin) and the
watchdog clamps the two together after the bands (`clampToVolume` /
`clamp_to_volume`, the law of `sim/cmd_kernel.py` `volume_clamp`): a command off
both axes past the ellipse is scaled back along its own direction onto it.
Other runs generate none of it and keep the per-axis clamp.
The host test pins the generated header against the bands derived from the
run, and the clamp on both sides of every band against the Python reference
(`cmd_envelope_vectors.h`); `tests/test_cmd_envelope.py` pins the generated
files against each other and, where the run's gitignored `config.json` is on
the machine, against it.

**Legal is not reliable.** Commanding the edge of the envelope (pivots at
`wz = 1.0`, sprints at the top of the speed band) measurably falls; walking while turning is
the best-trained regime. Aim at the middle: the goal source cruises at
0.6 m/s (or the band's maximum, if lower), caps yaw at 0.8, arcs toward the goal and pivots only when the goal
is behind it.

## Network

Station mode only: the robot joins the LAN (WPA2 minimum, hostname `bimo`)
with credentials stored in NVS by `wifi <ssid> <psk>` on the tether (bench
mode). Modem power save is off, because its ~100 ms latency spikes are the
wrong trade on a 20 Hz link with a 250 ms stale window. The robot beacons to
the address of the last valid command frame, and to nobody else.

## On UART0

UART0 is the board's one serial port: the `USB` connector's CP2102N and the
40-pin header's `P_TX`/`P_RX`, where the Pi connects
([sensor-expansion.md](sensor-expansion.md) §3), share it at 115200 baud. It
carries the same frames as the radio, beside CLI text, the boot log and the
observation dump. A datagram gives UDP each frame's length; on the stream each
side finds frames by their shape.

**Commands in** (`linkproto::Demux`, `framing.h`). At the start of a line,
`BM` begins a frame. After 14 bytes, if they decode as a 14 B frame (magic,
version, CRC), the frame is those 14 bytes; otherwise it runs to 24. Anything
else is a CLI line. A 24 B frame whose first 14 bytes happen to carry a valid
CRC (about 1 in 65536) would be cut short, so a sender on the stream never
sends one: it takes the next seq (`linkproto::extFrameSplits`). `bipedd`
sends every frame that way, after a `\n`, so each frame starts a line
whatever noise came before it.

**Beacons out** (`linkproto::TetherCommander`, `main/link_task.cpp`):

- **No commander** (no valid command frame on UART0 since boot): the tether
  is a console's. It beacons the classic 31 B frame while the loop runs
  (`run`), and nothing while benched. A console that never sends a frame sees
  the tether as it always was.
- **A commander**: the first valid command frame, an operator stop included,
  makes one of whatever is on the line, until the board restarts. From then on
  the link task beacons it at 10 Hz in every mode, benched too, with the bench
  diagnostic and the blocks its last frame asked for. It is the radio's
  assembly (`main/beacon.cpp`), so a request gets the same bytes on both. The
  classic beacon stops. A long CLI command does not stall it: it is written
  from the link task, not the CLI's.

Each beacon is written in one piece, so its bytes are contiguous on the wire,
but it can fall between two pieces of a CLI reply. A reader finds beacons by
the magic `BT`, the version and a length whose CRC checks, never by lines.
`bipedd` (`pi/bipedd/src/beacon_stream.hpp`) takes the longest valid length
once 75 bytes have arrived from the magic, or once the line has been quiet for
20 ms, and logs every other line as the board's text. It also puts that text
on the lab's bus, and writes CLI lines from the person holding control onto
UART0 between frames: the CLI as robo-control's `cli` topic
([pi/bipedd/README.md](../pi/bipedd/README.md#the-boards-command-line-on-the-bus)).

The radio and the tether keep a commander each. Both feed the one command
mailbox and the one arm latch, so the rule that a board has one commander
([pi/bipedd/README.md](../pi/bipedd/README.md), "bipedd is the only
commander") holds across the two as well. `tether` on the CLI shows whether
UART0 has a commander, what it asks for, and the frame counters.

## Consoles

Every commander lives off the control board, so the robot learns one wire
format, and a new commander is a class in `link/sources.py`, a front end on
`link/client.h`, or a client of the lab's bus, not a firmware change.

- **`bipedd`** (`pi/bipedd/`; [README](../pi/bipedd/README.md)): the
  commander on the robot's own Raspberry Pi, the board's single commander.
  It puts the biped on the lab's bus (robo-control's interface, like the
  rover's `roverd`) and turns the bus's control rules into frames.
  - Built from the firmware's own `linkproto` sources, as the consoles are.
  - It sends a frame only for a reason:
    - one per relayed intent;
    - the out-of-band stop burst;
    - the `HOME` hold;
    - one stand frame when control ends;
    - with its ARM level low, a registration frame (`ARM` low) every 2 s
      while no beacon arrives.

    With its ARM level high it sends nothing unprompted, so a robot nobody
    commands is left to the watchdog. After 10 s with neither a beacon nor a
    frame (twice `RELAX_MS`), it takes the robot as limp and drops its level.
  - It adopts the beacon's arm level once, before its first frame, as the
    table under "Taking control must not drop the robot" says. ARM edges
    come only from the holder's `arm` channel, from a stop, or from `HOME`.
  - **It must be the board's only commander.** The arm latch is one for all
    senders and the beacon goes to the last one, so a console sending to a
    board bipedd commands makes ARM edges against it and takes the beacon.
    `tools/estop.py` stays safe from anywhere. The README's "bipedd is the
    only commander" has the details, the tether included.
  - **It halts the Pi on a low pack.** Fresh beacons showing battguard at
    landing or safe for 5 s make it request the Pi's power-off (event
    `PI_HALT`; root units do the halt). It sends nothing for it: the robot's
    own reaction to the levels is battguard's.
  - It is built and tested against `link/link_twin.py` (`make bipedd-test`)
    and installed on the Pi by `make pi-deploy`, with no board address until
    the owner sets one in `/etc/biped.conf`; until then the consoles below
    talk to the board directly.

- **`bimo_tui`** (`link/tui.cpp`; `make -C firmware/host tui`): the terminal
  console, for SSH. Built from the firmware's own `linkproto` sources, so the
  bytes it sends come from the code the robot decodes with. Keys: `a`
  arm/disarm, arrows walk (0.4 m/s) and turn (±0.5 rad/s) while held,
  `space`/`s` stand (also clears an E-stop), `e` E-stop, `h` reset servos,
  `q` quit (disarms first). A terminal has no key-up event, so a motion key
  holds for `--hold-ms` (default 700) after the last auto-repeat; the console
  measures the repeat delay on screen.
- **`bimo_gui`** (`link/gui.cpp`; `brew install glfw`, then `make console`,
  which builds and opens it): the windowed console. Arming, the E-stop
  latch and frame building are shared with `bimo_tui` in `link/client.h`, so
  the two cannot disagree about what a keypress puts on the wire. A window
  adds:
  - **a real dead-man**: key release stands the robot on the next frame, and
    so does the window losing focus;
  - **the extended channels** as sliders (the 24 B frame, shown on screen);
  - **strip charts** of `vbat`, `up_z` and each commanded channel against its
    estimate;
  - **a SIM panel** that starts `sim/sil_twin.py` and draws its view in the
    window;
  - **RESET SERVOS** (`h`), amber and apart from the controls that stop
    things, because it is the way out of an emergency, not one;
  - **a SETTINGS panel** with every command-line flag editable live;
    socket-binding fields are applied on a button, not per keystroke;
  - **a BENCH view** (cameras + serial-bridge telemetry) when started with
    `--bench-telemetry` / `--cam-relay`; the `bench view` / `drive view`
    button switches.

  Default keys: arrows translate (`vx`, `vy`), PgUp/PgDn rotate, `a` arm,
  `space` stand, `e` E-stop, `h` reset servos, `r` record, `0` reset the
  extended channels, `q` quit. Every binding is rebindable in-app
  (`~/.bimo/keymap.conf`). `--headless` runs the same link loop with no
  window, taking `press forward` / `release forward` / `set crouch 0.8` on
  stdin; the end-to-end tests drive it that way, and it makes any figure
  reproducible from a command line. Sessions record to `hw_sessions/*.jsonl`.
- **`bimo_gui --readonly`**: an observer that cannot touch the robot.
  - **It has no transmit socket.** The socket is closed entering readonly
    and created leaving it, so the promise is enforced by the file
    descriptor, not the UI. Every control refuses out loud, and E-STOP reads
    **"(not yours)"**: an E-stop that seems to work while nothing goes out is
    worse than none.
  - **It draws no command traces**, since the beacon carries what the robot
    measured, never what another console asked for, and records telemetry
    rows only.
  - **TAKE CONTROL** (a button; unbound by default, because a stray key would
    hand the robot between consoles) makes it the commander; **WATCH ONLY**
    closes the socket again. Taking control needs `--host`: the beacons come
    from the relaying console, so the robot's address cannot be guessed.
- **`bimo_gui --bench-telemetry` / `--cam-relay`**: the bench view, for a
  robot driven over its serial tether (no WiFi beacon). Live camera panels
  and the serial CLI's readings in the same window, watch-only: with no
  `--host` the console starts as an observer. See
  [bench-console.md](bench-console.md).
- **A watcher needs the driver's help.** The robot beacons only to its last
  commander, and the only way to become that is to send a command, which
  steals the beacon and drives the robot. So the driving console relays:
  `--watch HOST[:PORT]` re-sends every accepted beacon byte for byte, and the
  watcher runs the same decode over the same bytes. `--watch` exists on
  `bimo_gui`, `bimo_tui` and `link/commander.py`; a `--readonly` console
  refuses it at startup.

  ```sh
  # driving machine
  bimo_gui --host <robot-ip> --watch <watch-ip>
  # watching machine
  bimo_gui --readonly
  ```

- **Taking control must not drop the robot.** The arm latch tracks a level
  across all senders, so a console that starts commanding an armed robot
  with `ARM` low puts a 1→0 edge on the wire and benches it mid-stride.
  `Intent::adopt()` adopts the level the beacon reports instead:

  | beacon says | adopted | why |
  |---|---|---|
  | any state but `BENCH` | armed | the loop is running; includes `FALLEN` and the pack states, where torque is off but the level is still high |
  | `ESTOP` | armed + E-stopped | the E-stop latch is a level too; dropping it would clear it at handover |
  | `BENCH` | disarmed | adopting "armed" would be a rising edge nobody asked for |
  | no fresh beacon | disarmed | nothing to adopt; benching a robot you cannot see is the right answer |

  Releasing control sends no parting disarm: someone else's frames hold the
  level high, and a disarm would bench the robot out from under them. With
  nobody driving, the robot's own watchdog is the failsafe.
- **`link/commander.py`**: streams a `link/sources.py` source at 20 Hz and
  never sets `ARM`. `--source script --script <name>` runs a timed sequence
  (`stand`, `walk`, `dash_stop`, `line_1m`, `turn`, `pivot`, `square`,
  `march`, `march5`, `stride1`, `stride1_03e`, `sidestep1`, `crouch1`,
  `rom_feet`; for the policies on the 0.75 Hz gait clock, `stride1_02s`,
  `steps5_02s` and `back3_02s`: one stride, five steps and three steps back
  at 0.2 m/s, each ending 50 ms before its cycle boundary); `--source
  gamepad` reads sticks through pygame with a **held** dead-man (right
  shoulder; letting go must stop the robot) and B/circle as E-stop. Sticks
  (SDL2 Xbox/PS layout): left Y is vx through `stick_to_speed` (up =
  forward), left X is vy (left = +vy), right X is wz (left = +wz); vy and wz
  share one dead zone (0.15) and a linear map to `VY_MAX` and `W_MAX`.
  Every source's `poll(t)` returns `(vx, wz, flags, ext)`; `ext` is a dict of
  the extended channels (`vy`, `crouch`, `lift`, `foot_dx`, `foot_dz`; a key
  left out rides at its default), which `commander.py` passes to
  `encode_command`: a 14 B frame while every extra is at its default, the
  24 B frame otherwise. Scripts that return a dict (`sidestep1`, `crouch1`,
  `march`, `rom_feet`) and the gamepad's vy go out through that one path.
  `--source goal --goal X Y` is a goal-seeker that needs a world (x, y, yaw)
  feed as 12-byte datagrams on UDP 4212 (`sources.PoseFeed`); nothing
  feeds it the [leg-odometry pose](#the-leg-odometry-pose) yet, and neither twin publishes one.
- **`link/arm_script.py`**: arms over the radio, runs a `sources.py` script
  with `ARM` held, and ends the run with the RESET SERVOS edge: `ARM|HOME`
  sent while still armed, then `ARM`-off frames until the robot's `diag` says
  `DISARMED_HOME` (the firmware slews home, rolls the hips out and back,
  reads every joint back and releases torque itself, about 8 s;
  `HOME_PENDING` until then). `HOME_NOT_REACHED`, any other home verdict, no
  telemetry or no verdict within `--home-wait` seconds (default 16) sends
  `ESTOP` as the release and exits 2. A bare `ARM`-off disarm is not an
  ending: it releases torque where the robot stands, and a stride run that
  ended that way toppled 1.2 s later. `--stay-armed` skips the ending.
  `FALLEN`, a servo fault or `up_z` < 0.5 for 0.3 s instead sends `ESTOP`,
  disarms, homes after a 3 s hold for the spotter, and exits 2.
  `--check-prep <run>` first reads `standclock` and `shape` back over the
  Wi-Fi CLI (`tools/robot_prep.sh --check`) and refuses to send a frame when
  they differ from the run's `config.json`. `link/osc_probe.py` and
  `link/crouch_probe.py` end the same way (`Driver.home_and_release`).

## Simulated robots behind the link

Both answer on the robot's ports (4210/4211 by default) with the same
`link/protocol.py:Supervisor` composition the firmware runs, so every
console can be exercised on a laptop.

- **`link/link_twin.py`**: plant-free. Protocol, arm latch, watchdog, mode
  and 10 Hz telemetry, nothing else: `vx_est`/`wz_est` echo the applied
  command, `vbat` is 11.4 V, `up_z` 1.0, and requested joint angles are a
  slow deterministic wobble. A `HOME` edge is the firmware's home, timed as
  `cli.cpp` `homeAll`/`homeVerify` time it: torque on, the joints slew to
  the home pose (minimum-jerk, the longest move at 300 steps/s, 2.5-8 s),
  then the hip rolls' play take-up (4.1 s with the 700 ms settle), with
  `HOME_PENDING` in the beacon throughout; then `DISARMED_HOME`, torque
  released, and the joints rest at the home pose until the next arm
  (`tests/test_link_twin_home.py`). Flags: `--boot-armed`, `--no-cal` (refuses to
  arm, like an uncalibrated robot), `--deaf-home` (ignores `HOME`, like
  firmware that does not know it). It is what the console end-to-end tests
  drive. For a commander under test (`bipedd`'s suite), more options:
  - `--bind` sets the listening address;
  - `--ready-file` writes the two ports once bound;
  - `--record` writes every datagram received, decoded, as JSON lines;
  - `--power` adds the power block when asked for;
  - `--leg-odom` plays a `LEG_ODOM=1` board: the [pose frame](#the-leg-odometry-pose), the applied command integrated;
  - `--control` reads faults on stdin: `fall`, `restart`, `batt N`,
    `pack MV`, `servo_err MASK`, `cal 0|1`, `silence S` (out of reach),
    `mute S` (a one-way link: frames act, no beacon goes out);
  - `--state-log` writes every change of link state or torque as JSON
    lines, which is what it did while beaconing nobody;
  - `--flight HOST:PORT` sends flight records there as the board's recorder
    does ([flight-recorder.md](flight-recorder.md)): a ctrl tick record per
    control tick armed, an idle one at 10 Hz benched, a 1 Hz hello, a fresh
    boot_id per start and `restart`, carrying the twin's own state (off
    without it; with `--pty`, `rec <ip>[:port]` on its CLI turns it on), and
    `--flight-log` writes each record sent as a hex line. The sim launch
    (`robo/robot.json`) points it at bipedd on loopback.
- **`sim/sil_twin.py`**: the firmware's own control code (`libctrl_sil`:
  observation, gait clock, network, actuation) driving the CPU plant behind
  the real link, so a console drives the same control law the robot runs.
  `--run-name` picks the policy (it needs `sim/runs/<run>/config.json` and
  `sim/sil/weights/<run>.silw.json`), `--hang` welds the torso at stand
  height (the test-stand analogue), `--stream-port` serves the rendered view
  that `bimo_gui`'s SIM panel draws, `--record` writes an mp4, `--obs-csv`
  writes the fed observations in `obsdump` format, and `--plant`,
  `--act-delay-ticks`, `--act-lag-hz`, `--play-deg` load it like the
  hardware. `--viewer` is [mirror mode](mirror-mode.md). Armed, it runs
  the robot's fall guard (`fallguard::kPolicyLimits`, read from the
  header): a fall ends the run, torque off, and benches it with
  `DISARMED_FALL` ([sil-harness.md](sil-harness.md#the-twin-behind-the-link)).
  With `--hang` the torso cannot tip, so it never trips.

**What the twins do not model yet** (robo-control `plan.md` §6 item 7, "Twin
gaps"; the console launches `link_twin.py`, so its gaps come first): the
takeover ramp, the flail guard, and what the battery and rail guards do
(`link_twin.py` only reports the battguard level `--control batt N` sets).
Its CLI is a stand-in (`tether`, `rec`; no track path). `sil_twin.py` also
has no CLI or track path, and its home releases torque where the plant lies
instead of slewing to the stand. Closed: flight records (`link_twin.py
--flight`) and `link_twin.py`'s home slew.

```sh
.venv/bin/python link/link_twin.py                       # plant-free robot
.venv/bin/python sim/sil_twin.py --hang                  # firmware stack + plant
firmware/host/build/bimo_tui --host 127.0.0.1
```

## Checking the link

```sh
.venv/bin/python link/verify_udp.py --host <robot-ip> [--seconds 10]
```

Sends **disabled** stand frames (`ENABLE` off, zero command, no `ARM`) at
20 Hz and listens for the beacon: proves both directions and measures loss
without moving anything. A benched robot answers `BENCH`. It passes if at
least one valid frame arrives and more than half the expected 10 Hz beacons
are heard. Point it at a benched robot only: its `ARM`-off frames disarm a
robot another console has armed. On the tether, `wifi` shows association,
IP, RSSI, frame counters (`cmd rx`, `bad`, `tlm tx`) and the current
commander; `tether` the same for UART0; `ntp` shows the clock.

## How the firmware implements it

The C side is a transcription of the Python reference, checked against its
bytes:

1. `crc16Ccitt`, `encode/decodeCommand`, `encode/decodeTelemetry`: ports,
   checked against `0x29B1` and the golden vectors.
2. `Watchdog`: a port with no I/O; it takes `now_ms`.
3. `clampToEnvelope` / `clampExtToEnvelope`: the limits are the generated
   `cmd_envelope.h` (the deployed policy's training config), checked against
   `cmd_envelope_vectors.h`.
4. The loop: receive → decode → `ArmLatch` / `HomeLatch` →
   `Watchdog.accept()` → `state()` → `commandExt()` → policy → servo bus at
   50 Hz. `link/protocol.py:Supervisor` is that composition in Python, used
   by both twins. On the robot: `main/wifi_link.cpp` (UDP),
   `main/link_task.cpp` (UART), `main/beacon.cpp` (the beacon both send),
   `main/ctrl_task.cpp` (the loop). `link/link_twin.py --pty` plays the
   UART side on a pseudo-terminal.
5. `RELAX`, `ESTOP`, `FALLEN`, `VSAFE` and `BENCH` → torque-enable
   (register 40) off, one broadcast frame to every servo.

Not modelled anywhere: WiFi's real jitter distribution, and ESP32 socket
behaviour under load.
