# 2026-11-29: the bench loop gets its own task (#297)

*Record for PR "#297: poseTick on its own task", stacked on PR #355. Not flashed. Nothing in this change was run on
the robot.*

## Why

The track player, the pose stream, the stance trim and `balance` run in `cli::poseTick`. Until this change it ran on
the housekeeping task, after that task had drained the CLI queue. Every CLI line, tether or Wi-Fi, ran to completion
before the next tick, and so did its reply. The 2026-11-25 stall (plain `imu`, ~115 ms in every double support,
[the snap record](2026-11-25-weight-shift-snap-sim.md)) was one such line. PR #355 made `imu` fast and refuses the slow
lines while the loop plays. It left two things open:

- `wifiSay` waits up to 2 s (`wcli::Server::kStallMs`) when the client's 6.4 KB window is full;
- a tether reply over the UART's 512 B TX buffer waits for the wire (115200 baud: ~11.5 B/ms). `stat`, allowed while
  playing, is ~1 KB, so it stalled the loop for ~40 ms.

PR #355 named the general fix: give `poseTick` its own task.

## What moved where

| | before | after |
|---|---|---|
| railTick, fallTick, servoRamTick, benchVbatTick, packSenseTick, flailTick, homeVerify, poseTick, recorderTick | `housekeeping`, after the CLI lines and link edges, every iteration | `benchloop` (`main/bench_loop.cpp`), the same calls in the same order, every iteration, with the bench lock held |
| the iteration's sleep | `housekeeping`: 10 ms less the recorder's bus time | `benchloop`: the same rule. `housekeeping` now sleeps a plain 10 ms |
| CLI lines (tether, Wi-Fi), the link's arm and home edges | `housekeeping` | `housekeeping`, each with the bench lock held (`bench::runLine`, `runLinkMode`, `runLinkHome`) |
| a line's reply | written to the tether or Wi-Fi sink as printed | written as printed while nothing plays; while the loop plays it is held in RAM and sent after the lock is released (`benchloop::HeldReply`) |
| the loop's own prints (pose/balance/track verdicts, TS lines, home readbacks) | `houseSay`: tether UART + recorder + Wi-Fi async, from inside the tick | the recorder at once (the loop's own ring), then a 2 KB lock-free text ring that `housekeeping` writes to the tether and the Wi-Fi client (`benchloop::TextRing`) |
| bench flight records and their events | the house ring | a third ring, the bench loop's (heap); events say `src` 2 |

The pure half, `firmware/components/benchloop/`, is host-tested with threads (`firmware/host/test_benchloop.cpp`).

## The design

**One lock, not a rewrite.** `cli.cpp` (5.5 k lines) keeps its bench state as file statics written "housekeeping
task only". Making each of them safe on its own (per-object locks, or posting every command to the loop as a
message) would touch most of the file. Instead one FreeRTOS mutex, the bench lock, is held by `housekeeping` for each
line and by `benchloop` for each iteration. One task at a time is ever in `cli.cpp`, as the comments assumed. The lock
never covers a wait on I/O:

- A line's reply is held whenever a bench tick must run on time (`cli::benchHoldsReplies()`). That covers:
  - the loop playing: a pose stream (which a `balance`/`trim` hold keeps alive), a track, or a trace tail;
  - a home's take-up and readback pending;
  - a flail/stop hold waiting to autohome;
  - a latched fall waiting for its pick-up;
  - the loop armed.

  `wifiSay`'s window wait and the UART's buffer wait then happen after the release. Otherwise the reply passes
  straight through, as before, so `scan` or `help` still print live.
- A held Wi-Fi reply, and its end marker, are sent the no-wait way (`wifiSayNoWait`, `endCommandNoWait`). On a full
  window the client is marked lagging and its oldest chunks are overwritten (counted lost), as for async output.
  Without this, housekeeping could still sit 2 s on a stalled client after the release, with a tether `track stop`
  or `release` queued behind it while the track plays. The allowlist refusal, which is sent outside the lock, does
  the same when the loop's last iteration found it busy (`bench::busy()`). The tether has no no-wait path: its wait
  is bounded by the wire, at ~11.5 B/ms, and by 200 ms if the UART stops sending (then the text is dropped).
  The hold is 2 KB, more than `track steps`' 1632 B buffer (the per-step poll, one write) and `stat` (~1 KB). A reply
  that overflows it is sent under the lock and counted (`stat`: "sent under the lock"). The gate refuses the long
  prints, so the count should stay 0.
- The loop never touches the tether UART or the Wi-Fi CLI's mutex. It writes its text to the recorder (lock-free) and
  to the text ring (lock-free, drops and counts when full). `housekeeping` drains the ring every iteration.

**A held reply and the tether's beacon (2026-12-20).** The `link` task beacons a commander on UART0 (#395). The UART
driver holds its TX lock for the whole of one write and spins while its buffer is full, and a held reply is one string
of up to 2 KB. Written at once it would keep the link task out for ~130 ms of wire time (2 KB less the 512 B buffer, at
~11.5 B/ms). Meanwhile that task reads neither command frames nor an operator stop, and housekeeping spins at its
inherited priority 5, above the IMU sampler. PR #355 therefore writes one line at a time. That is enough there, but
not under the bench lock. FreeRTOS takes an inherited priority back only when the task holds no mutex at all (ESP-IDF
5.4.4, `tasks.c`, `xTaskPriorityDisinherit`), and housekeeping still holds the bench lock. So it stayed at 5 after the
first beacon that waited, and took the TX lock again for every line. `help` (~4.4 KB) gets there both ways: it passes
straight through while idle, and it overflows the 2 KB hold while armed.

So `uartSay` sends pieces of at most 64 B, and before each one it sleeps until the driver reports 228 B free
(`benchloop::PacedTx`). Then that piece and a 75 B beacon behind it both go in at once, and neither task spins in the
driver. The reported size alone does not say that a line fits: the ring is no-split, and an empty one reports 484 B
where 240 B may go in. `firmware/host/test_benchloop.cpp` checks the 64/228 pair in every state of the ring. A beacon
can now land inside a text line, the observation dump's too; bipedd takes frames out of the text by their CRC.

A `LEG_ODOM=1` image with `stat odom tether on` writes a second frame, the 32 B pose, behind the beacon (#445, 2026-12-25).
228 B does not cover a third write, so the pose goes out only when the driver reports 172 B or more, and otherwise with a
later beacon. The same test checks that pair in every state of the ring.

Modelled on Linux with ESP-IDF's own FreeRTOS kernel and ring buffer, the real `benchloop` code and a 115200-baud UART
(not measured on the robot). Worst of 8 beacon phases, in ms:

| print | link task silent, before | after | IMU sample gap, before | after | loop waits for the lock, before | after |
|---|---|---|---|---|---|---|
| `help`, idle | 376 | 20 | 359 | 4 | 363 | 392 |
| `help`, armed | 324 | 20 | 307 | 4 | 319 | 364 |
| `track steps`, 17 lines, held | 38 | 20 | 18 | 4 | 0 | 0 |
| `track steps`, 17 lines, idle | 124 | 20 | 103 | 4 | 110 | 136 |
| one 1.5 KB `obsdump` record | 133 | 20 | 116 | 4 | 0 | 0 |

20 ms is the link task's own read timeout and 4 ms the sampler's period. The bench loop still waits for the whole of a
long reply that is written under the lock, as before: only while nothing plays (idle), or armed, where its ticks have
no bus.

The recorder had the same kind of burst: a held reply becomes one event per line, and housekeeping's ring has 16
slots, so a full `track steps` (17 lines) lost one. `flight::outputText` now sleeps 5 ms after every 8 lines of one
text, on housekeeping only, and the sender (every 4 ms) empties the ring.

What the lock still covers is a command's own work. The #355 gate (`wcli::benchLoopRefusal`) refuses every command
that can take more than ~10 ms while the loop plays, and it stays. The refusal text now says "this would hold its
lock past a tick" instead of "on this task". The `imu` form of the refusal was 138 B, past `say()`'s 128 B line buffer,
so it lost its end ("first" and the CR LF); it is two writes now.

**Ordering.** A line's held reply is sent before `housekeeping` drains the loop's text, so a reply still comes before
the async line it caused (e.g. `pose: done`). The recorder orders all three rings by the one per-boot `seq`.

**Why not run the ticks on `ctrl`.** `ctrl` is idle while benched, but it has no mutexes in the control path by
design, and it is paced by a hardware timer. The bench ticks do blocking bus transactions (the recorder's 3.4 ms
SYNC READ, a 3 ms reply timeout per silent servo) and print. Putting them on `ctrl` would put that and the bench lock
into the task whose overruns disarm the robot.

## Priority, core, stack

| task | core | priority | stack |
|---|---|---|---|
| `ctrl` | 1 | `configMAX_PRIORITIES - 2` (23) | unchanged |
| `stream` (identification, transient) | 1 | 3 (was 6) | 4 KB, unchanged; now takes the bench lock per tick |
| **`benchloop`** | **1** | **3** | **8 KB (heap)** |
| `nettime` (transient) | 1 | 2 | unchanged |
| Wi-Fi 23, lwIP 18, `link` 5, `wifi_link` 5, `imu` 4, `flightrec` 3 | 0 | | unchanged |
| `housekeeping` | 0 | 2 | 8 KB, unchanged (below) |

- **Core 1.** On core 0 the Wi-Fi driver, lwIP, the link tasks, the IMU sampler and the recorder's sender can all
  preempt a priority-2 or -3 task. On core 1 only `ctrl` can. While benched, `ctrl` only services its watchdog, and
  benched is the only time the loop drives the bus. Armed, the loop's ticks find the bus taken and return. They never
  preempt `ctrl` (lower priority), and `ctrl` never takes the bench lock.
- **Priority 3.** Its value matters on core 1 only against `stream` and `nettime`. It also sets the priority that
  `housekeeping` inherits while it holds the lock the loop waits on. At 3 that boost stays below the IMU sampler and
  the link tasks on core 0, so a held line cannot starve them.
  - `stream` waits on the same lock, so it runs at 3 as well. At its old 6 it would have lifted housekeeping above
    the link tasks (5) and the IMU sampler (4).
  - At 3 it shares core 1 with the bench loop. It already waits for the loop's iterations on the lock, so its tick
    timing is what it was.
- **Stack 8 KB.** The compiler's call graph (`-fcallgraph-info=su` over the bench loop's sources, indirect calls
  mapped to the loop's sink) gives ~1.1 KB of our own frames on the deepest path. The deepest paths are `flailTick` →
  `homeAll` → `startSmooth` → a bus read, and `poseTick` → `say()` → the loop's sink → `flight::outputText` → `event`.
  Add newlib's `vsnprintf` with `%f` (~1.5 KB) and the UART driver, and the estimate is ~3 KB. 8 KB is what
  housekeeping had for the same calls, a margin for what the graph cannot see. `stat` now prints the high-water mark
  for both tasks.
- **Memory.** Static DRAM is 98.5 % used (2.8 KB left; it was 3.9 KB), so the loop's stack and buffers come from the
  heap once at boot, before the policy's heap placement: stack 8 KB and its task block, the recorder's third ring and its scratch 9.7 KB, the text ring
  2 KB, the hold 2 KB, about 21 KB of the ~105 KB free with Wi-Fi up. `stat` prints the free heap and its minimum.
  The deployed float net takes no heap. An int8 profile (`v6legs256`) places ~21 KB fewer bytes of its layers in RAM.
- **Cadence unchanged.** The loop sleeps 10 ms less the recorder's bus time, as housekeeping did, and `poseTick`
  still evaluates when 20 ms have passed. It is not changed to `vTaskDelayUntil`, which would alter the stream's rate
  (one change per run).

- **Housekeeping's stack stays 8 KB (static).** The same call graph puts housekeeping's deepest path at ~2.5 KB of
  our own frames: `houseTask` → `wcliExecute` → `runLine` → `execute` → `cmdSread` → a SYNC READ → a sink → the
  recorder. Adding `vsnprintf` and the drivers gives ~4.3 KB, against a 10-30 measurement of ~2.8 KB used with less
  code. Cutting to 6 KB would free 2 KB of static DRAM but leave < 2 KB over an estimate nobody has measured, and an
  overflow panics the board. Static DRAM still has 2.8 KB. Shrink it once `stat` on the robot has shown the
  watermark after a walk and a full CLI session.

## Shared-state audit

Every piece of state the bench loop touches, who else touches it, and what makes that safe now.

| state | writers / readers | protection |
|---|---|---|
| the servo bus (UART1) while benched | CLI commands; the loop: pose stream writes, the home's moves and readback, the recorder's SYNC READ, `servoRamTick`, `benchVbatTick`, the fall/flail autohome; the `stream` task | the bench lock. `streamTask` takes it around each tick's read and write (before, it could collide with the recorder's idle read), and ends once the robot is armed. Armed: `ctrl` alone, by the mode handover (`g_mode_request` / `g_ctrl_owns_bus`, `shared.h`), unchanged |
| the pose stream (`s_traj_*`, `s_sw`, the trace) | `pose`, `move`, `home`, `sweep`, `release`, `trace` / `poseTick` | bench lock |
| the track (`s_track_*`, the lift gate, the step log) | `track ...`, `liftgate` / `trackTick` | bench lock |
| stance trim and roll balance (`s_trim_*`, `s_bal_*`, configs, logs) | `trim`, `balance`, `pose ... S/B` / `trimTick`, `balTick` | bench lock |
| the home (`s_home_*`) | `home`, the link's home edge / `homeVerify` | bench lock |
| fall, flail, hold (`s_hold_pending`, the bench `Detector`) | `execute`, `fall`, `flail`, `bench` / `fallTick`, `flailTick`; from ctrl the counters `g_armed_falls`, `g_armed_holds`, `g_op_stops` | bench lock; the counters are atomics with one writer each, unchanged |
| the rail (power lite) | `rail` / `railTick`; ctrl's drop calls | bench lock between the CLI and the loop; ctrl's side unchanged |
| the calibration | `cal` writes / the loop and the recorder read | bench lock |
| `say()`'s line buffer, `g_remote` | both tasks | bench lock |
| the INA219 (`g_sense`, its handle) | `packSenseTick` / `volt`, `batt`, `imu reinit` (detach) | bench lock; the I²C mutex for the transfer, unchanged |
| the IMU sample | the sampler writes / ticks and `imu` read | the sampler's `portMUX` copy, unchanged |
| `g_imu_bias_allow` | `poseTick` | atomic |
| the mode (`g_mode_request`) | `cmdMode` (a line or the arm edge, both on housekeeping under the lock); ctrl and the rail toward bench only | atomic, unchanged; only housekeeping arms, so the Wi-Fi CLI's bench-only check before a line still holds |
| flight records and events | ctrl, housekeeping, the bench loop / the sender | one lock-free single-producer ring per producer task and per-producer scratch (new: the bench ring, `bindBenchTask`, `src` 2); `max_push_house` by compare-and-swap. The recorder's bench state (back-off, idle rate, the tick scratch) is the loop's alone |
| the loop's printed text | the loop / housekeeping | `TextRing`, lock-free; drops are counted and reported on the tether |
| a line's reply | housekeeping only | `HeldReply` |
| the Wi-Fi CLI server (`g_srv`) | the wcli task, housekeeping | its own mutex, unchanged. The loop no longer takes it |
| the tether UART's TX | housekeeping: replies, the classic beacon, the obs dump, the loop's text; the `link` task: its commander's beacon (#395) and "line too long" | the UART driver's TX lock, held for one `uart_write_bytes`. The loop no longer writes it. `uartSay` sleeps until a piece of at most 64 B, and a beacon after it, fit the buffer, so the link task does not wait for text (above) |
| `g_telemetry.vbat_mv` | the recorder's bench read, the rail, ctrl | atomic, several writers as before (unchanged) |

Added 2026-12-20, for what `main` gained since:

| state | writers / readers | protection |
|---|---|---|
| the UART0 commander (`g_tether_*`, #395) | the `link` task writes / housekeeping (the classic beacon's rule, `tether`) | atomics, one writer. `TetherCommander`, `Beacon` and its schedule are the link task's locals |
| what a beacon reads (`g_pack_mv`, `g_pack_reads`, `g_telemetry`, the joint pose, `battGuard().level()`, the rail's snapshot) | the loop (`packSenseTick`, the recorder's bench read), ctrl, the rail / `link` and `wifi_link` | as on `main`: atomics, the sequence-counted pose buffer, single loads. `g_pack_*`'s one writer moved from housekeeping to the loop |
| the home pose and the arms' fitted flags (#368) | `cal` writes / `home`, `move`, the fall/flail autohome | bench lock, with the rest of the calibration. The v3 → v4 migration runs at boot, before the tasks |
| the leg odometry's estimator (`g_feed`, its cost sums; `LEG_ODOM=1`) | the loop, in `recordBench`; ctrl, in `recordFlight` while armed | one at a time by the bus handover. The loop ticks it inside the bench lock and only with the mode at bench and the bus not ctrl's. Arming needs the lock, so ctrl cannot start in the middle of a bench tick, and ctrl gives the bus up only at the start of a later tick than its last `recordFlight` |
| its published pose, counters and costs | the ticking loop writes / `stat`, `stat odom` on housekeeping | atomics; fields may tear against each other, as on `main` |
| its reset (`stat odom reset`) | housekeeping counts a request up / the ticking loop applies it at its next tick | two atomics, one writer each. Housekeeping never touches the estimator |
| its timing (`stat odom time`) | housekeeping, on an estimator of its own on the stack | no shared state. It computes for some ms with the bench lock held, so the gate refuses it while the loop plays |
| its 10 Hz `odom` events | the loop through `flight::event`, ctrl through `flight::ctrlEvent` | each into its own task's ring: the bench ring (`src` 2), ctrl's ring (`src` 1) |

Added 2026-12-30, for the calibration guards, the get-up and the walking reference (#454, #417):

| what | runs on | why it is safe |
|---|---|---|
| `run`'s check that the calibration fits the body (`armRefused`, `cal_guard.h`), typed or from the link's arm edge | housekeeping, in the lock | the check, the position reads and the store of `kRun` are one hold of the lock. No tick of the loop drives a servo in between, and nothing changes the calibration that was checked: `cal` writes on housekeeping too, and only while benched |
| `home`'s check (`homeAll`), typed or from the link | housekeeping, in the lock | the reads, the refusal and torque-on are one hold. A refusal has already ended a playing track, `balance` and `trim`; a pose stream goes on to its target. Both as on `main` |
| the same check in the autohome after a fall or a hold | the loop, in the lock | `force` is false there: only a typed `home force` skips the check, and only on the tether (`g_remote` is set and cleared inside the lock). A refusal leaves a fall latched and limp, or a hold stiff, and is tried again after 1 s |
| that refusal's text | the loop, through its text ring and its recorder ring | at most one line of ~90 B for each of the 13 leg and neck joints, and ~400 B around them: ~1.6 KB, inside the 2 KB text ring if housekeeping has drained it. The recorder's ring holds 16 lines; the seam check prints at most 13 before the position reads begin, and those give the sender time |
| the power-lite rail while an autohome is refused | the loop, in the lock | `homePowered` closes K1 for the reads and opens it again, so K1 cycles once per try for as long as the robot is held upright, and CLI lines wait for up to ~1.2 s per try. As on `main`: `fall autohome off` ends it. A hard stop from the link still drops the rail during the wait: `ctrl` does it, without the lock |
| `cal show`, `stat`, `cal zero/dir/set/load` and their seam check | housekeeping, in the lock | the loop and the recorder read the calibration in the lock. `ctrl` reads it only while it owns the bus, when `cal` refuses to write |
| the boot check (`bootCalCheck`) | app_main | before either task exists. Memory only |
| the get-up's notes (`g_getup_notes`, `g_getup_note`, `g_getup_off_deg`, `g_getup_joints_off`) | `ctrl` writes / the loop prints them (`getupTick`, at the top of `fallTick`) | atomics with one writer; `ctrl` bumps the counter last. The "last seen" count is a static that only the loop touches. Two notes inside one iteration print as the later one, as on `main` |
| a get-up refused before torque | `ctrl` | it asks for bench and gives the bus up at its next tick, like a fall. The loop drives the bus only when both say so |
| the walking reference's status (`g_walkref`) | `ctrl` writes / `walkref` on housekeeping | atomics; fields may tear against each other. `zero_action` has one writer, housekeeping |
| `walkref time` | housekeeping, in the lock, on a state of its own on the stack | shares nothing with the reference `ctrl` runs. 200 ticks of arithmetic: refused while the loop plays, as every `walkref` form is |
| `flail stopgrace` | housekeeping writes / `ctrl` reads | an atomic |
| the `stream` task when the robot is armed | `stream` | it went on writing its servo's goal on a bus that was `ctrl`'s, since `ctrl` takes no lock. It now asks for the mode inside the lock, each tick, and ends |

Before either task runs, `bootGainCheck` (app_main) uses the bus with no lock. The house task's banner prints only.

## Tests and builds

- `firmware/host/test_benchloop.cpp` (`make host`, ASan/UBSan, 86 checks):
  - the hold passes writes through while idle, holds them while playing, keeps the printed order, and sends and
    counts an overflow;
  - the text ring keeps order, wraps, drops whole strings when full, and passes 20 000 lines between two threads;
  - two threads stand in for the tasks, with a reply sink that waits 400 ms (a full Wi-Fi window). With the reply sent
    under the lock, the loop's longest lock wait is ~800 ms; with the hold it is ~0 ms (asserted < 150 ms; 0.0 ms
    measured). With nothing playing the reply still goes out under the lock, as before.
  - a held line goes through the no-wait sink (overflow included); a tether `track stop` queued behind a Wi-Fi reply
    whose client has stopped ACKing runs after 400 ms without it and after 0.0 ms with it (asserted < 150 ms).
- `tests/test_posetick_task.py`, source guards:
  - the loop runs the nine ticks in the old order, inside the lock, with the old sleep;
  - housekeeping runs none of them, and every line and edge goes through the lock;
  - no file outside `cli.cpp` calls into the CLI any other way;
  - the loop never touches the UART or the Wi-Fi CLI;
  - the stream task locks around its bus I/O, and ends once the robot is armed;
  - each recorder producer has its own ring;
  - the core, priority and stack match this record and the task table;
  - the hold is larger than `track steps`' reply;
  - replies are held through a home, a hold, a latched fall and an armed loop;
  - a held Wi-Fi reply and its end marker never wait.
- `tests/test_cli_no_stall.py`: its premise test is restated, because a line still holds the loop's lock and the gate
  stays.
- `tools/flight_reader.py gaps S.frec [--over 50] [--fail-over MS]`: the bench loop's tick gaps while it plays, with
  the CLI lines at each (`tests/test_flight_recorder.py`). This is the bench check's instrument.
- Builds: `make firmware` and `make firmware POWER_LITE=1` link.
  - The default image is `0x11cb40` B, up 2.5 KB from `0x11c150` (63 % of the app partition free). Static DRAM is
    177 952 B (98.5 %, 2.8 KB left; it was 176 792 B). IRAM is unchanged.
  - The power-lite image is `0x1206c0` B. Static DRAM is 178 128 B (98.6 %, 2.6 KB left).
- Builds on the main of 2026-12-20 (the link task's stack alone grew by 1 KB there, #395):

  | image | PR #355: bytes, static DRAM left | this branch: bytes, static DRAM left |
  |---|---|---|
  | `make firmware` | `0x11cd90`, 2 888 B | `0x11d790`, 1 728 B (99.0 % used) |
  | `POWER_LITE=1` | `0x120920`, 2 712 B | `0x121300`, 1 552 B (99.1 %) |
  | `LEG_ODOM=1` | `0x11e2b0`, 2 728 B | `0x11eca0`, 1 568 B (99.1 %) |

- With the calibration guards and the get-up (2026-12-30), `POWER_LITE=1`: PR #355 `0x121e70` B, 2 592 B of static DRAM
  left; this branch `0x122e10` B, 2 144 B left (98.8 % used). The get-up image (`POLICY=v6ar POWER_LITE=1`) is the
  tightest, and no gate builds it: on this branch it overflowed static DRAM by 96 B. The loop's task block and its
  recorder scratch (720 B) now come from the heap, which leaves it 624 B. The compiled frames of the loop's autohome with its refusal
  (`flailTick` → `homeAll` → `sayTooFar` → `say` → the recorder) add up to ~0.7 KB, inside the stack estimate above.

## Bench check (next robot session, after PR #355's own step; one change per run)

The loop on the stand, `rec` on to the collector, the tether connected:

1. **Headroom.** `stat` twice over Wi-Fi, idle. (Typed on the tether at idle, `stat` prints through the lock and
   shows a lock wait of about 55-62 ms on a healthy image.) The second shows: period max ≈ 10-11 ms; lock wait max < 1 ms; "sent under the
   lock 0"; stack free ≥ 2 KB for the bench loop and ≥ 1 KB for housekeeping; heap free > 40 KB.
2. **A long tether print while the loop plays.** Start a hold, `pose <stand> s2000 BL` or a held `trim`. Then send
   `stat` over the tether 20 times at 1 Hz. Each reply is ~1 KB, past the 512 B UART buffer.
   - Old firmware (#355 only): each one blocked the loop ~40 ms.
   - Predicted now: `tools/flight_reader.py gaps <session> --over 30` lists no gap at the `stat` lines. The last
     `stat` shows lock wait max < 5 ms and "replies held while busy" counting up.
3. **A stalled Wi-Fi client while the loop plays.** Same hold, `tools/wcli_bridge.py` (or `tools/wcli.py --linger`)
   holding a session that sends `stat` once a second. Send it SIGSTOP for 5 s, then SIGCONT. Its replies and the
   loop's async lines then sit un-ACKed in the 6.4 KB window, which is the case where `wifiSay` waited up to 2 s.
   - Predicted: no gap over 30 ms in `gaps`, and "sent under the lock 0".
   - If the window never fills in 5 s (too little output), this run shows nothing; the 400 ms host test covers the
     mechanism.
4. **A tether stop behind a stalled Wi-Fi client.** Play a short track in the air (or hold a pose). Keep a Wi-Fi
   session sending `track` once a second, SIGSTOP it, and send `track stop` (or `release`) on the tether.
   - Predicted: the stop takes effect at once, with no tether reply delayed by ~2 s and the track ending at its next
     step end.
   - `wcli` on the tether afterwards shows lost chunks for the stalled client: the price of not waiting.
5. **The walk.** The README's forward 8 at 40 mm, T 4, no `--td-pause`, then `tools/flight_reader.py gaps <session>
   --fail-over 50`.
   - Predicted: exit 0 (no gap over 50 ms anywhere, where PR #355 alone predicts none over 80).
   - Predicted: p50 ≈ 23 ms, as before (the cadence is unchanged).
   - `stat` after the walk: "sent under the lock 0", "loop lines dropped 0", and the stack watermarks as in step 1.

Falsified if a gap over 50 ms lines up with a CLI line the gate allows. That would mean a command's own work holds
the lock: name it and add it to the gate. Also falsified if the period p50 moves by more than 2 ms: the cadence
changed.

## Open, not done here

- A command the gate allows still holds the lock for its own bus work. Examples are `pos <id>` (≤ 3 ms per
  transaction) and `pose` / `home` (they replace the stream). The 2026-11-25 table measured 79 ms for `pose` and
  112 ms for `home`. Those figures included their replies, and how much of each was the reply was not measured. The
  walk's gaps (step 4) will show it.
- The text ring drops loop lines (counted, reported) if housekeeping is busy for ~10 TS lines. The recorder still has
  every one.
- The stack figure is an estimate from static frames. The watermark in `stat` is the measurement, after a walk.
