// Bring-up CLI over USB serial (UART0).
//
// This is what turns the board into a bench tool: assign servo IDs, check
// enumeration, read positions, jog a joint, set the middle position, release
// torque. It is the firmware side of docs/wiring.md's bring-up checklist,
// replacing the vendor web UI's job with something scriptable over the tether.
//
// It runs on core 0 at low priority and may only touch the servo bus while the
// control loop has handed it over (shared.h: Mode::kBench). Every bus command
// checks that.
//
// THREADING (bench_loop.h). Two tasks call in here: housekeeping (execute,
// linkMode, linkHome) and the bench loop (the *Tick functions, homeVerify,
// recorderTick). Each call is made with the BENCH LOCK held, so the state this
// file keeps "housekeeping task only" has one task in it at a time, and the
// servo bus one driver while benched. bootGainCheck and bootCalCheck run before
// either task.
#pragma once
#include <stddef.h>
#include <stdint.h>

namespace cli {

// Where output goes. A function pointer, not printf, so the CLI has no
// dependency on the console and can be exercised off-target.
using Sink = void (*)(const char* text);

// Execute one line. `line` is NUL-terminated and has no trailing newline.
// `remote` = it came over the Wi-Fi CLI (wifi_cli.cpp): the persistent
// writers (NVS, servo EEPROM) and safety-latch clears refuse themselves, and
// `rec` changes apply in RAM only -- on top of the Wi-Fi allowlist.
void execute(const char* line, Sink out, bool remote = false);

// The banner printed at boot and by `help`.
void banner(Sink out);

// The boot half of the Plan B gain gate (docs/servo-map.md section 4): read
// registers 21/22 from every servo the loop drives and compare with
// main/servo_gains.h. On any mismatch or silent servo it stores
// kRefusedGains in g_arm_result, so the BENCH beacon says so before anyone
// arms. `run` re-reads regardless; this is the early warning. Call it only
// while the CLI owns the bus (boot, before the control task starts).
bool bootGainCheck(Sink out);

// The calibration loaded or migrated at boot against the encoder's seam
// (cal_guard.h). The stored values are kept; false names each failing joint
// and puts kRefusedNoCal on the BENCH beacon, because `home` and `run` will
// refuse. Pure memory: no servo is read.
bool bootCalCheck(Sink out);

// `run` / `bench` on behalf of the wireless link (an ARM edge, see
// linkproto::ArmLatch). Called from the housekeeping loop, never from the
// link tasks. Same refusals as the typed `run`: no as-built calibration, or
// one that does not fit the body (cal_guard.h), no run -- the refusal is
// printed on the tether, and the client sees the robot stay BENCH in telemetry.
void linkMode(bool run, Sink out);

// The wireless "reset the servos" request (kFlagHome). Benches the loop,
// waits for the bus handover, then drives every joint to its home angle
// (home_pose.h) -- the standing pose, the arms folded. Housekeeping-task only, like every other bus command
// here. See cmdHome for why this one deliberately turns torque back ON.
void linkHome(Sink out);
// Called from the housekeeping loop every iteration: once a home's slew
// deadline has passed, read every joint back and store the REAL verdict
// (kDisarmedHome / kHomeNotReached) in g_arm_result. No-op when nothing
// is pending; cancels itself if the loop got armed in the meantime.
void homeVerify(Sink out);
// Smooth-pose streamer (`pose ... s<ms>`): a minimum-jerk profile from the
// positions at the command to the targets, streamed as per-servo sync writes
// from the bench loop task (bench_loop.h) at ~50 Hz. Zero velocity and acceleration at
// both ends, so nothing rings (Tom 2026-09-03: unison constant-speed moves
// made the crouch oscillation WORSE). No-op when idle.
void poseTick(Sink out);
// Power lite (main/power_rail.h): every housekeeping tick, before fallTick. Reports
// the rail's changes, and stops bench motion when it goes down.
void railTick(Sink out);
// Bench fall guard (cli.cpp): every housekeeping tick, before poseTick.
void fallTick(Sink out);
// STS3215 RAM response config (regs 85/81): re-applied when a benched check finds it reset.
void servoRamTick(Sink out);
// Benched pack voltage into the beacon (shared.h g_telemetry.vbat_mv), 1 Hz, idle bus only.
void benchVbatTick();
// Flail guard + operator stop, bench half (cli.cpp flailTickImpl): every
// housekeeping tick, right after fallTick. Takes over an armed-loop HOLD
// (shared.h g_armed_holds) and homes it once upright and still; stops bench
// motion on an operator stop (shared.h g_op_stops).
void flailTick(Sink out);
// True while the bench loop plays: a pose stream (which a `balance` or `trim`
// hold keeps alive), a track, or a trace tail -- the state in which the
// bench-loop gate refuses slow lines and a line's reply is held until the
// bench lock is released (bench_loop.h). Call with the bench lock held.
bool benchLoopPlaying();
// True while a line's reply must not wait on I/O with the bench lock held:
// benchLoopPlaying(), or a home's take-up/readback pending, or a flail/stop
// hold waiting to autohome, or a latched fall waiting for its pick-up, or the
// loop armed -- every state in which a bench tick (pose, home, flail, fall,
// rail) must run on time. Call with the bench lock held.
bool benchHoldsReplies();
// Flight recorder, bench side (main/flight_rec.h): call right after poseTick
// every bench loop iteration. Records the stream tick that just ran (one
// SYNC READ of the fitted servos, after the goal write), or an idle sample
// when nothing streams, and publishes mode-handover events. Returns the
// microseconds it spent, which the caller takes back out of its sleep so the
// pose stream's cadence is unchanged. 0 when the recorder is off or armed.
uint32_t recorderTick();

}  // namespace cli
