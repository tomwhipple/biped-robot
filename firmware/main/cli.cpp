#include "cli.h"

#include <math.h>
#include <stdarg.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include <new>

#include "balance/roll_pi.h"
#include "balance/stance_trim.h"
#include "fallguard/fallguard.h"
#include "flailguard/flailguard.h"
#include "flailguard/heading_hold.h"
#include "gaitplay/lift_gate.h"
#include "gaitplay/track.h"
#include "getup/deployed.h"
#include "linkproto/framing.h"
#include "obs/actuation.h"
#include "obs/assembler.h"
#include "obs/obs_spec.h"
#include "policy/mlp.h"
#include "railguard/railguard.h"
#include "scsbus/bus.h"
#include "scsbus/gains.h"
#include "walkref/deployed.h"
#include "wcli/wcli.h"
#include "bench_loop.h"
#include "board.h"
#include "cal_guard.h"
#include "cal_store.h"
#include "flight_rec.h"
#include "imu_sampler.h"
#include "leg_odom.h"
#include "link_task.h"
#include "home_pose.h"
#include "mech_envelope.h"
#include "net_bench.h"
#include "power_rail.h"
#include "pack_sense.h"
#include "run_args.h"
#include "servo_gains.h"
#include "shared.h"
#include "wifi_link.h"
#include "wifi_cli.h"
#include "timesync.h"

#include "driver/i2c_master.h"
#include "esp_heap_caps.h"
#include "esp_system.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

namespace cli {
namespace {

// "Housekeeping task only", below and throughout this file, means: touched
// only with the BENCH LOCK held (bench_loop.h). Housekeeping holds it for each
// CLI line and link edge, the bench loop task for each iteration of its ticks,
// so one task at a time is in here -- the rule these comments were written to.
char g_line[128];      // one owner at a time (the bench lock's holder), no heap

// True while execute() runs a line that came over the Wi-Fi CLI
// (wifi_cli.cpp). Housekeeping task only, like everything here.
bool g_remote = false;

// The second lock on the Wi-Fi CLI's door. The allowlist (components/wcli
// policy.cpp) already refuses these lines over Wi-Fi; this refuses them again
// at the write itself, so a slip in one table is not enough to reach NVS,
// servo EEPROM or a safety latch from the air. True = refused (and said).
bool tetherOnly(Sink out, const char* what) {
    if (!g_remote) return false;
    out("refused over Wi-Fi (tether only): ");
    out(what);
    out("\r\n");
    return true;
}

// Settle time between writing an ID and re-checking it.
//
// A servo assigned ID 10 through the vendor web UI came back as ID 1 on
// 2026-07-26; the same assignment through this path survived a power cycle.
// That is n=1 each way and the mechanism is NOT established -- a too-early
// power cut, a repeated "Set New ID" against a stale listID, and the vendor's
// LockEprom() addressing the new ID rather than the old all fit the evidence,
// and the last of those is what this code does too. So do not read this delay
// as a diagnosis. The verify below is the part that actually earns its keep:
// whatever the cause, a lost ID stops being silent.
constexpr int kEepromCommitMs = 2000;

// `home`'s slew rate, steps/s (~0.45 rad/s). Half `pose`'s bench default:
// see cmdHome for why this move in particular is the slow one.
constexpr long kHomeStepsPerSec = 300;

const char* statusName(scsbus::Status s) {
    switch (s) {
        case scsbus::Status::kOk: return "ok";
        case scsbus::Status::kTimeout: return "timeout";
        case scsbus::Status::kBadReply: return "bad-reply";
        case scsbus::Status::kWrongId: return "wrong-id";
        case scsbus::Status::kTxFail: return "tx-fail";
        case scsbus::Status::kBadArg: return "bad-arg";
    }
    return "?";
}

void say(Sink out, const char* fmt, ...) __attribute__((format(printf, 2, 3)));
void say(Sink out, const char* fmt, ...) {
    va_list ap;
    va_start(ap, fmt);
    vsnprintf(g_line, sizeof g_line, fmt, ap);
    va_end(ap);
    out(g_line);
}

// The bus is only ours while the control loop is benched. Refusing here is
// what stops a curious `move` from fighting the policy for the same joint.
scsbus::Bus* claimBus(Sink out) {
    if (robot::g_mode_request.load() != robot::Mode::kBench ||
        robot::g_ctrl_owns_bus.load()) {
        out("busy: the control loop owns the bus -- run `bench` first\r\n");
        return nullptr;
    }
    if (!robot::g_bus) {
        out("no bus\r\n");
        return nullptr;
    }
    // Power lite: nobody is listening with the rail off. `home` and an arm power it
    // themselves; everything else waits for a deliberate `rail on`.
#if BIMO_POWER_LITE
    if (!robot::rail::busUp()) {
        out("rail off: the servos have no power -- `rail on` first (`rail` for why)\r\n");
        return nullptr;
    }
#endif
    return robot::g_bus;
}

// Split on spaces in place. Returns argc.
int split(char* s, char** argv, int max) {
    int argc = 0;
    while (*s && argc < max) {
        while (*s == ' ' || *s == '\t') ++s;
        if (!*s) break;
        argv[argc++] = s;
        while (*s && *s != ' ' && *s != '\t') ++s;
        if (*s) *s++ = 0;
    }
    return argc;
}

long num(const char* s, long fallback = -1) {
    char* end = nullptr;
    const long v = strtol(s, &end, 0);
    return (end && end != s) ? v : fallback;
}

// -- commands --------------------------------------------------------------

// A bus joint named on the command line: its joint name (`L_knee`) or its
// servo ID (`7`). Returns the bus index (obs/bus_map.h), or -1.
int parseBusJoint(const char* s) {
    for (int b = 0; b < obs::kNumBusJoints; ++b) {
        if (!strcmp(s, obs::kBusJointNames[b])) return b;
    }
    char* end = nullptr;
    const long id = strtol(s, &end, 10);
    if (end && end != s && *end == 0) {
        return obs::busIndexOfId(static_cast<int>(id));
    }
    return -1;
}

bool isNumber(const char* s) {
    char* end = nullptr;
    strtol(s, &end, 0);
    return end && end != s && *end == 0;
}

void cmdScan(Sink out) {
    scsbus::Bus* bus = claimBus(out);
    if (!bus) return;
    out("scanning IDs 0-253 ...\r\n");
    int found = 0;
    const obs::Calibration& cal = robot::calibration();
    for (int id = 0; id <= scsbus::kMaxId; ++id) {
        if (!bus->ping(static_cast<uint8_t>(id))) continue;
        ++found;
        int32_t pos = 0;
        uint8_t volt = 0, flags = 0;
        bus->readPosition(static_cast<uint8_t>(id), pos);
        bus->readVoltageDeciVolts(static_cast<uint8_t>(id), volt);
        bus->readStatus(static_cast<uint8_t>(id), flags);
        // Name it if it is one of ours, so a mis-numbered servo is obvious.
        const int b = obs::busIndexOfId(id);
        say(out, "  id %3d  pos %5ld  %4.1f V  err 0x%02X  %s%s\r\n", id,
            static_cast<long>(pos), volt / 10.0, static_cast<unsigned>(flags),
            b >= 0 ? obs::kBusJointNames[b] : "-",
            (b >= 0 && !cal.fitted[b]) ? " (NOT FITTED in cal)" : "");
    }
    say(out, "%d servo(s)\r\n", found);
}

void cmdPing(Sink out, int argc, char** argv) {
    scsbus::Bus* bus = claimBus(out);
    if (!bus) return;
    if (argc >= 2) {
        const long id = num(argv[1]);
        say(out, "id %ld: %s\r\n", id,
            bus->ping(static_cast<uint8_t>(id)) ? "present" : "no reply");
        return;
    }
    // No argument: every bus joint, bus order, against the fitted set.
    const obs::Calibration& cal = robot::calibration();
    int missing = 0, fitted = 0;
    for (int b = 0; b < obs::kNumBusJoints; ++b) {
        const uint8_t id = obs::kBusServoId[b];
        const bool ok = bus->ping(id);
        if (cal.fitted[b]) {
            ++fitted;
            if (!ok) ++missing;
        }
        say(out, "  %-12s id %2d  port %c  %s\r\n", obs::kBusJointNames[b], id,
            obs::kBusPort[b],
            cal.fitted[b] ? (ok ? "ok" : "MISSING")
                          : (ok ? "answers, but NOT FITTED in cal"
                                : "not fitted"));
    }
    say(out, "%d of %d fitted servos present\r\n", fitted - missing, fitted);
}

void cmdId(Sink out, int argc, char** argv) {
    if (tetherOnly(out, "`id` writes servo EEPROM")) return;
    scsbus::Bus* bus = claimBus(out);
    if (!bus) return;
    if (argc < 3) { out("usage: id <old> <new>\r\n"); return; }
    const long a = num(argv[1]), b = num(argv[2]);
    if (a < 0 || a > scsbus::kMaxId || b < 0 || b > scsbus::kMaxId) {
        out("ids must be 0-253\r\n");
        return;
    }
    if (bus->ping(static_cast<uint8_t>(b)) && a != b) {
        say(out, "refusing: id %ld already answers -- two servos with the "
                 "same id will not enumerate\r\n", b);
        return;
    }
    const uint8_t old_id = static_cast<uint8_t>(a), new_id = static_cast<uint8_t>(b);
    bool ack_lost = false;
    const scsbus::Status st = bus->setId(old_id, new_id, &ack_lost);
    if (st == scsbus::Status::kBadArg) {
        say(out, "id %ld -> %ld: %s\r\n", a, b, statusName(st));
        return;
    }
    // An ID write that reports ok has still only reached the EEPROM cell, not
    // committed it. Cutting power inside that window loses the change silently
    // -- exactly how a servo set through the vendor web UI came back as ID 1
    // on 2026-07-26. Hold, then prove the servo answers to the new ID before
    // saying anything reassuring, so nobody unplugs on the strength of "ok".
    // The servo decides the verdict, not the ack: a rename can land with its
    // ack lost (#101), so read reg 5 back from whichever id answers, then reg
    // 55, and re-lock an EEPROM left open.
    vTaskDelay(pdMS_TO_TICKS(kEepromCommitMs));
    uint8_t got = 0xFF;
    const bool at_new = bus->readU8(new_id, scsbus::kRegId, got) == scsbus::Status::kOk &&
                        got == new_id;
    const bool at_old = !at_new && bus->readU8(old_id, scsbus::kRegId, got) == scsbus::Status::kOk &&
                        got == old_id;
    if (!at_new && !at_old) {
        say(out, "id %ld -> %ld: %s, and NEITHER id answers after commit -- rescan "
                 "before trusting it\r\n", a, b, statusName(st));
        return;
    }
    const uint8_t now_id = at_new ? new_id : old_id;
    uint8_t lock = 0xFF;
    if (bus->readU8(now_id, scsbus::kRegEepromLock, lock) == scsbus::Status::kOk && lock == 0) {
        bus->lockEeprom(now_id);
        lock = 0xFF;
        bus->readU8(now_id, scsbus::kRegEepromLock, lock);
    }
    const char* lock_note = lock == 1   ? "EEPROM locked"
                            : lock == 0 ? "EEPROM STILL UNLOCKED: `gains` with torque off re-locks it"
                                        : "EEPROM lock unread: `reg <id> 55` before trusting it";
    if (!at_new) {
        say(out, "id %ld -> %ld: NOT renamed (%s); id %ld answers, %s\r\n", a, b,
            statusName(st), a, lock_note);
        return;
    }
    if (ack_lost) {
        say(out, "  note: id %ld -> %ld: the ID write's ack was lost, but the servo "
                 "answers to %ld\r\n", a, b, b);
    } else if (st != scsbus::Status::kOk) {
        say(out, "  note: id %ld -> %ld reported %s, but the servo answers to %ld\r\n",
            a, b, statusName(st), b);
    }
    say(out, "id %ld -> %ld: ok, verified after commit -- safe to power down (%s)\r\n",
        a, b, lock_note);
}

void cmdPos(Sink out, int argc, char** argv) {
    scsbus::Bus* bus = claimBus(out);
    if (!bus) return;
    if (argc < 2) { out("usage: pos <id>\r\n"); return; }
    const long id = num(argv[1]);
    scsbus::Feedback f{};
    const scsbus::Status st = bus->readFeedback(static_cast<uint8_t>(id), f);
    if (st != scsbus::Status::kOk) {
        say(out, "id %ld: %s\r\n", id, statusName(st));
        return;
    }
    say(out, "id %ld  pos %5ld  spd %5ld  load %4ld  %4.1f V  %u C  "
             "err 0x%02X\r\n",
        id, static_cast<long>(f.position), static_cast<long>(f.speed),
        static_cast<long>(f.load), f.voltage_dv / 10.0,
        static_cast<unsigned>(f.temperature_c),
        static_cast<unsigned>(f.status));
}

// Refuse a goal write while torque is off (or unreadable). STS servos
// AUTO-ENABLE torque when a goal position arrives, so "torque is off, this
// is inert" is FALSE -- that assumption drove every joint through its hard
// stop and broke both feet off on 2026-08-02. Motion is now an explicit
// two-step: `torque`, then the move.
bool torqueGate(scsbus::Bus* bus, Sink out, uint8_t id) {
    uint8_t on = 0;
    const scsbus::Status st = bus->readU8(id, scsbus::kRegTorqueEnable, on);
    if (st != scsbus::Status::kOk) {
        say(out, "id %d: cannot read torque state (%s) -- refusing to write "
            "a goal blind\r\n", id, statusName(st));
        return false;
    }
    if (on == 0) {
        say(out, "id %d: torque is OFF, and a goal write would auto-enable "
            "it and MOVE the joint. `torque %d` first if you mean it.\r\n",
            id, id);
        return false;
    }
    return true;
}

// Clamp bench ticks to the joint's CALIBRATED mechanical envelope, when the
// target servo is one of the bus's. Raw 0..4095 is the encoder's range, not
// the mechanism's -- the difference is a horn driving a printed part past its
// stop. The envelope (mech_envelope.h, one row per bus joint) is the measured
// mechanical truth, deliberately separate from the plant's policy range: a
// row may be wider than the policy trains in, where it names its evidence
// (split introduced 2026-08-03 after the clamp cut short a manual ROM session
// at the plant's limits).
int32_t clampTicks(uint8_t id, int32_t ticks, bool* hit) {
    if (hit) *hit = false;
    const int b = obs::busIndexOfId(id);
    if (b < 0) return ticks;    // not a bus servo: encoder range only
    const obs::Calibration& cal = robot::calibration();
    const int32_t a = obs::busAngleToStepsRaw(b, robot::kMechLo[b], cal);
    const int32_t c = obs::busAngleToStepsRaw(b, robot::kMechHi[b], cal);
    const int32_t lo = a < c ? a : c, hi = a < c ? c : a;
    if (ticks < lo || ticks > hi) {
        if (hit) *hit = true;
        return ticks < lo ? lo : hi;
    }
    return ticks;
}

int32_t clampToJointRange(uint8_t id, int32_t ticks, Sink out) {
    bool hit = false;
    const int32_t k = clampTicks(id, ticks, &hit);
    if (hit) {
        const int b = obs::busIndexOfId(id);
        const obs::Calibration& cal = robot::calibration();
        const int32_t a = obs::busAngleToStepsRaw(b, robot::kMechLo[b], cal);
        const int32_t c = obs::busAngleToStepsRaw(b, robot::kMechHi[b], cal);
        say(out, "id %d: %ld is outside %s's range [%ld..%ld]%s, clamped to "
            "%ld\r\n", id, static_cast<long>(ticks), obs::kBusJointNames[b],
            static_cast<long>(a < c ? a : c), static_cast<long>(a < c ? c : a),
            robot::g_cal_from_nvs ? "" : " (UNCALIBRATED defaults!)",
            static_cast<long>(k));
    }
    return k;
}

static void balStop(Sink out, const char* why);
static void trimStop(Sink out, const char* why);
static bool balLanding(Sink out);
static bool fallLocked(Sink out);

// Benched with torque HELD after an armed-loop hold (the flail guard or a
// soft operator stop; shared.h g_armed_holds), and watched: flailTickImpl. A
// bench motion takes it over and clears this where it STARTS, as does letting
// every servo go. A refused or status-only command must not: a robot still
// held would no longer be watched, nor released by `bench`.
// s_hold_home: it waits for the robot to be upright and still, to home it.
// Housekeeping task only.
static bool s_hold_pending = false, s_hold_home = false;

// Someone works on single servos of a held robot (`release 12`, `middle 12`, `move`, `stepresp`):
// it stays held and watched, but no home may start under their hands.
static void holdNoHome(Sink out) {
    if (!s_hold_pending || !s_hold_home) return;
    s_hold_home = false;
    out("  still HOLDING, and it will not home itself now: `home`, or `release` / `bench` = limp\r\n");
}

void cmdMove(Sink out, int argc, char** argv) {
    scsbus::Bus* bus = claimBus(out);
    if (!bus) return;
    if (balLanding(out) || fallLocked(out)) return;
    if (argc < 3) { out("usage: move <id> <ticks> [ms]\r\n"); return; }
    const long id = num(argv[1]);
    const long ticks = num(argv[2], 2048);
    const long ms = argc >= 4 ? num(argv[3], 0) : 0;
    // Optional 5th arg: goal SPEED in steps/s (register 46). Without it the
    // servo slews at maximum and the goal-time argument is effectively
    // ignored -- measured 2026-07-26 at ~3000 steps/s for a "9000 ms" move.
    // A commanded speed is what makes a slow constant-velocity sweep (and so
    // a friction measurement) possible at all.
    const long spd = argc >= 5 ? num(argv[4], 0) : 0;
    // Optional 6th arg: ACC register value (100 steps/s^2 per LSB). The
    // loop and every prior bench write sent 0; the 2026-08-31 FRF measured
    // a ~10 rad/s^2 tracking cap at gait amplitudes, so this exists to
    // probe what the servo's accel profile actually does with the value.
    const long acc = argc >= 6 ? num(argv[5], 0) : 0;
    if (ticks < 0 || ticks > 4095) {
        out("ticks must be 0-4095 (2048 == middle)\r\n");
        return;
    }
    // An arm that is NOT FITTED has no row known to be in the plant's frame
    // (#368), so its envelope clamp below would be in the wrong frame too.
    {
        const int b = obs::busIndexOfId(static_cast<int>(id));
        if (robot::isArmBusJoint(b) && !robot::calibration().fitted[b]) {
            say(out, "REFUSED: %s is NOT FITTED -- `cal set` its plant-frame row "
                "first (docs/servo-map.md 3.2, #368)\r\n", obs::kBusJointNames[b]);
            return;
        }
    }
    if (!torqueGate(bus, out, static_cast<uint8_t>(id))) return;
    balStop(out, "move"); trimStop(out, "move");
    const uint8_t ids[1] = {static_cast<uint8_t>(id)};
    const int32_t tgt[1] = {clampToJointRange(static_cast<uint8_t>(id),
                                              static_cast<int32_t>(ticks),
                                              out)};
    const scsbus::Status st = bus->syncWritePositions(
        ids, tgt, 1, static_cast<uint16_t>(ms),
        static_cast<uint16_t>(spd), static_cast<uint8_t>(acc & 0xFF));
    say(out, "move id %ld -> %ld ticks, %ld ms, spd %ld, acc %ld: %s\r\n", id,
        ticks, ms, spd, acc, statusName(st));
    holdNoHome(out);    // one servo: the others are still held
}

// Smooth-pose streamer state (poseTick). Housekeeping task only.
static bool s_traj_active = false;
// `sweep` (cmdSweep): a lateral-roll sine riding on the held double-support pose, for system
// identification (2026-11-01: the one-leg balance oscillates at ~1.9 Hz on a hard floor). Any new
// stream (startSmooth) ends it.
struct RollSweep {
    bool on = false;
    int32_t amp = 0;               // ticks, same sign on all four roll joints (= lateral pelvis shift)
    int nf = 0;
    float f[12] = {};
    TickType_t t0 = 0;
    float roll0 = 0.0f;
};
static RollSweep s_sw;
static TickType_t s_traj_t0 = 0, s_traj_last = 0;
static long s_traj_ms = 0;
static float s_traj_headroom = 1.0f;    // servo speed = (gap to the next sub-target) / tick x this
static uint8_t s_traj_acc = 0;          // servo acceleration register (100 steps/s^2 per LSB)
static int32_t s_traj_bigstep = 1;      // write at once when a joint has this many ticks to go
static long s_traj_minint_ms = 20;      // ... else wait this long between writes (>= 1 tick)
// ZV input shaping (z<tenths of Hz>): the profile is the average of itself
// and a copy delayed by half the period of the structural mode, so the
// vibration the second half excites cancels the first half's. 0 = off.
static long s_traj_zv_ms = 0;
static float s_traj_floor = 15.0f;      // f<steps/s>: minimum servo speed near the ends
// Servo trace (T<id> token, `trace` to print): during the stream and for
// kTraceTailMs after it, poseTick reads one servo's position/speed/load every
// tick -- the leg-side instrument for end-of-motion shake (Tom 2026-09-03:
// "you were going to instrument this for hard numbers"; the pelvis IMU
// cannot see the legs).
constexpr int kTraceMax = 400;
constexpr long kTraceTailMs = 1200;
static uint8_t s_trace_id = 0;
static int16_t s_trace_pos[kTraceMax], s_trace_spd[kTraceMax], s_trace_load[kTraceMax];
static uint16_t s_trace_ms[kTraceMax];
static int s_trace_n = 0;
static bool s_trace_on = false;
static TickType_t s_trace_until = 0;
// Per BUS joint (obs/bus_map.h), with a mask of the joints this stream moves:
// a 10-target policy-order `pose` streams the policy's joints and leaves the
// rest alone; an unfitted servo is never on the wire.
static bool s_traj_on[obs::kNumBusJoints];
static int32_t s_traj_start[obs::kNumBusJoints];
static int32_t s_traj_tgt[obs::kNumBusJoints];
static int32_t s_traj_nom[obs::kNumBusJoints];      // nominal target at the last tick (no balance, no abort)
static int32_t s_traj_sent[obs::kNumBusJoints];     // last goal written per joint
static uint16_t s_traj_spd[obs::kNumBusJoints];     // ... and its speed
static TickType_t s_traj_tsent[obs::kNumBusJoints]; // ... and when
// Flight recorder hand-off (cli::recorderTick, flight_rec.h): set by the
// stream tick that just ran, consumed by recorderTick in the same housekeeping
// iteration. Housekeeping task only.
static bool s_rec_ticked = false;
static int64_t s_rec_t0 = 0;
static uint32_t s_rec_work_us = 0;
static bool s_rec_wrote = false;
static bool s_rec_written[obs::kNumBusJoints];

// -- stance-leg IMU roll balance (`pose ... B<L|R>`, `balance`) -------------
// Closed-loop roll on top of the open-loop streamer, for a one-leg stand: each
// poseTick the fused torso roll, relative to the roll captured when the pose
// was issued, drives a PI (balance/roll_pi.h) whose output is added to the
// STANCE leg's ankle-roll and hip-roll targets -- through the calibrated
// envelope clamp and the per-joint dir, exactly like the nominal targets. The
// swing leg is untouched. It rides on the streamer, so it persists through the
// hold after the min-jerk move ends, and it stops at the next pose (except a
// same-side `pose ... B`, which CONTINUES it: balance::continues), `move`,
// `home`, `release`/`torque`, or when the loop is armed. Same code for either
// stance: no side-specific gains or offsets (the sim's roll joints mirror).
//
// SAFETY: if |roll - ref| passes the abort limit, or the attitude read fails
// or goes stale, the correction FREEZES at its last value (the targets keep
// being held) and a message says so. Nothing here ever releases torque.
//
// Threading (shared.h): housekeeping task only. The attitude comes from
// robot::peekImu(), a copy under the sampler's own critical section.
static balance::Config s_bal_cfg;       // balance::Config defaults = the sim-chosen gains
static balance::RollBalance s_bal;
static char s_bal_side = 0;             // 'L' / 'R' while engaged
static int s_bal_ba = -1, s_bal_bh = -1;    // bus index of the stance ankle roll / hip roll
static TickType_t s_bal_last = 0;
static float s_bal_roll = 0.0f;
static float s_bal_rate = 0.0f;         // last body roll rate, rad/s
static int32_t s_bal_dta = 0, s_bal_dth = 0;    // current correction, ticks (dir applied)
static balance::State s_bal_shown = balance::State::kOff;
static uint32_t s_bal_clamps = 0;       // writes the envelope clamp cut short
constexpr uint32_t kBalStaleMs = imu::kLostMs;   // an attitude older than this is a failed read
constexpr int kBalLogMax = 600;         // 25 Hz -> 24 s
static uint16_t s_bal_log_ms[kBalLogMax];
static int16_t s_bal_log_roll[kBalLogMax], s_bal_log_err[kBalLogMax], s_bal_log_u[kBalLogMax];  // 0.01 deg
static int16_t s_bal_log_rate[kBalLogMax];      // 0.1 deg/s (saturating)
static int s_bal_log_n = 0;
static TickType_t s_bal_t0 = 0;
static bool s_bal_log_odd = false;
static bool s_bal_hold_said = false;
// ABORT (roll_pi.h): the correction fades, then every joint of the stream returns
// to s_bal_home (where the B CHAIN began: the first `pose ... B` of a run of
// same-side continuations, i.e. the double-support pre-lift pose) -- from where
// its nominal target was when the abort fired. Torque stays on throughout.
static int32_t s_bal_from[obs::kNumBusJoints];      // nominal target at the abort tick
static int32_t s_bal_home[obs::kNumBusJoints];      // landing target: start of the B chain
static bool s_bal_from_set[obs::kNumBusJoints];
static bool s_bal_landed_said = false;
static long s_bal_abort_ms = -1;                    // ms since engage when it fired (-1 = not aborted)
static long s_bal_landed_ms = -1;

// -- stance-hip roll trim through the lift (`pose ... S<L|R>[h]`, `trim`) ----
// balance/stance_trim.h: the stepper's own stance-hip trim on the tick, with a learned per-side trim T.
// S<L|R> on the raise and swing poses (CLOSED: the first S pose of a chain takes the reference roll and
// ramps T in over its own min-jerk progress), S<L|R>h on the lowering (HOLD: frozen), the next pose
// without S fades the correction to 0 over `fade`. Only the stance hip roll target moves. While a
// correction is live every new pose starts from the stream's NOMINAL targets, so the correction is
// never counted twice. A chain on the other side, or a fresh chain while the old correction still
// fades, leaves that correction fading on its own hip (the residual). An abort (|e| past the limit, no
// IMU) freezes the correction and fades it: no pose change, the upper layer owns the foot. `B<L|R>`
// (roll_pi above) is untouched; a pose cannot carry both.
// Threading: housekeeping task only, like the balance above.
static balance::TrimConfig s_trim_cfg;
static balance::StanceTrim s_trim;
static int s_trim_bh = -1;              // bus index of the stance hip roll
static int32_t s_trim_dth = 0;          // its correction, ticks (dir applied)
static bool s_trim_ramp = false;        // the chain's first move: ramp T in over its progress
static TickType_t s_trim_last = 0;
static float s_trim_roll = 0.0f;
static balance::TrimState s_trim_shown = balance::TrimState::kOff;
static uint32_t s_trim_clamps = 0;
// An abort is latched until the next `trim` read (which reports it once and clears it): a later S pose
// opens a new chain, and the abort must not vanish with it.
static bool s_trim_abort_latched = false;
static char s_trim_abort_side = 0;
static float s_trim_abort_err = 0.0f;
static bool s_trim_abort_imu = false;
static int s_tres_bh = -1;              // residual: the previous chain's fading correction ...
static int32_t s_tres_ticks0 = 0;       // ... its ticks when it was handed over ...
static float s_tres_left_s = 0.0f;      // ... the fade time left then ...
static float s_tres_since_s = 0.0f;     // ... and the time since
static int32_t s_tres_dt = 0;           // its current ticks

// -- gait track (`track`, #297 B2) --------------------------------------------
// gaitplay/track.h: time-stamped leg keyframes the host appends WHILE they play (rolling), sampled at the
// 50 Hz pose tick on the robot's own clock. The frames' gait phase drives the stance trim above through
// balance::TrimDriver -- the one support-state mechanism a policy's gait clock uses too. `track play`
// moves to the first frame over a lead-in (min-jerk), then plays. `track stop`, or a queue that runs dry
// at a step end, finishes the step and moves to that step end's rest pose (feet down, pelvis centred).
// `track halt` (the walking-safe abort): the targets freeze where they are, the trim fades -- nothing
// returns to a pre-lift pose. A trim abort freezes and fades the correction while the track goes on (the
// upper layer owns the feet). Anything that ends the stream or the trim (move, home, STOP, FALL, torque,
// arming) ends the track. One "TS" line per single support: the host's step-to-step telemetry.
// The lift gate (gaitplay/lift_gate.h, `liftgate`): at a frame the host flagged kGate (the last double-support
// frame before a lift-off) the clock is parked while the body is off level or moving, so no foot leaves the
// floor on it. The TS line of a gated step ends with " G <ms held>"; a hold past the timeout ends the track from
// that double support (both feet down: the rest pose of the last step end, or the pose as it is) and prints
// "TS <n> <side> GATE-TIMEOUT ...", which the `track` reply repeats. No kGate frame: nothing changes.
// Threading: housekeeping task only.
static gaitplay::Track* s_trk = nullptr;    // heap, at the first `track` command (trackAlloc)
static bool s_track_on = false;             // the pose stream belongs to the track (lead-in included)
static bool s_track_trim = true;            // `track play notrim`: open loop
static long s_track_lead_ms = 0;
static int s_track_bus[gaitplay::kJoints];  // bus index of each frame joint (gaitplay::kLegJoints order)
static int32_t s_track_want[obs::kNumBusJoints];    // this tick's track targets (envelope-clamped)
static uint32_t s_track_prev_t = 0;         // `track add`: the previous timeline frame's time
static uint32_t s_track_t = 0;              // the last sampled track time, ms
static uint32_t s_track_clamps = 0;
static bool s_track_dry_said = false;
static gaitplay::State s_track_shown = gaitplay::State::kIdle;
static balance::TrimDriver s_track_drv{s_trim};
constexpr int kTrackStepLog = 16;
static balance::StepReport s_track_log[kTrackStepLog];
static uint32_t s_track_nsteps = 0;         // single supports reported since `track play`
static gaitplay::LiftGate s_gate;           // the lift gate; its config outlives a track, `liftgate set` / on / off
static int32_t s_gate_g = -1;               // the hold before the last gate frame, ms (-1 = none since the last chain began)
static int32_t s_gate_chain = -1;           // ... the one the single support in progress began after
static int32_t s_track_g[kTrackStepLog];    // per reported single support: G ms (-1 = not gated)
static bool s_gate_timed_out = false;       // the track ended at a gate timeout ...
static uint32_t s_gate_to_n = 0, s_gate_to_held = 0;     // ... after this many single supports, a hold of this long ...
static char s_gate_to_side = 0;
static float s_gate_to_dev = 0.0f, s_gate_to_rate = 0.0f;    // ... looking at this (deg, deg/s)

// " G <ms>" for a gated step (the hold before its lift-off), "" for one with no gate frame: old tracks print as before
static const char* gSuffix(char* buf, size_t n, int32_t g) {
    buf[0] = 0;
    if (g >= 0) snprintf(buf, n, " G %ld", static_cast<long>(g));
    return buf;
}

// The gate's events for the operator and the flight record (they ride the recorder as the CLI output lines)
static void gateAnnounce(const gaitplay::GateOut& go, Sink out) {
    const double d2r = 57.29578;
    switch (go.ev) {
        case gaitplay::GateEvt::kHoldStart:
            say(out, "track GATE hold %c at %lu ms: roll %+.1f deg from its settled double support, rate %+.1f deg/s -- the clock is "
                "parked, the joints hold\r\n", go.side, static_cast<unsigned long>(go.t_ms), static_cast<double>(go.dev_rad * d2r),
                static_cast<double>(go.rate_rad_s * d2r));
            break;
        case gaitplay::GateEvt::kHoldEnd:
            say(out, "track GATE released after %lu ms\r\n", static_cast<unsigned long>(go.hold_ms));
            s_gate_g = static_cast<int32_t>(go.hold_ms);
            break;
        case gaitplay::GateEvt::kPass:
            s_gate_g = 0;
            break;
        case gaitplay::GateEvt::kTimeout:
            s_gate_timed_out = true;
            s_gate_to_n = s_track_nsteps;
            s_gate_to_side = go.side;
            s_gate_to_held = go.hold_ms;
            s_gate_to_dev = static_cast<float>(go.dev_rad * d2r);
            s_gate_to_rate = static_cast<float>(go.rate_rad_s * d2r);
            say(out, "TS %lu %c GATE-TIMEOUT held %lu ms dev %+.1f rate %+.1f -- the body did not settle: track ENDED, both feet "
                "down (rest pose of the last step end, else the pose as it is)\r\n", static_cast<unsigned long>(s_track_nsteps + 1),
                go.side, static_cast<unsigned long>(go.hold_ms), static_cast<double>(s_gate_to_dev), static_cast<double>(s_gate_to_rate));
            break;
        default:
            break;
    }
}

static void trackEnd(Sink out, const char* why) {
    if (!s_track_on) return;
    s_track_on = false;
    const uint32_t steps = s_trk->steps();
    s_trk->clear();
    s_track_prev_t = 0;
    s_track_shown = gaitplay::State::kIdle;
    s_track_drv.reset();
    s_gate.abandon();
    say(out, "track ended (%s) at %lu ms, %lu step ends; the joints hold their last goals\r\n", why,
        static_cast<unsigned long>(s_track_t), static_cast<unsigned long>(steps));
}

// Roll (rad) from the fused attitude and, when asked, the body roll rate: the
// latest 4 ms gyro sample about the BODY x axis (imu::Sample::gyro is already
// through the mount rotation and bias-calibrated; + about x tips the torso to the
// robot's right, the same sign as the roll). A non-finite rate comes back as is:
// RollBalance::update turns it into an IMU fault.
static bool balReadRoll(float* roll, float* rate = nullptr) {
    imu::Sample smp{};
    uint32_t age = 0;
    if (!robot::peekImu(smp, &age) || !smp.valid || age > kBalStaleMs) return false;
    if (rate != nullptr) *rate = smp.gyro[0];
    return balance::rollFromUp(smp.up, roll);
}

static int32_t balTicks(int bus, float rad) {
    const obs::Calibration& cal = robot::calibration();
    return obs::busAngleToStepsRaw(bus, rad, cal) - obs::busAngleToStepsRaw(bus, 0.0f, cal);
}

// true (and says so) while a balance abort is landing the lifted foot: a new
// goal now would cut the landing short, so `pose` and `move` refuse it.
static bool balLanding(Sink out) {
    if (!s_bal.aborted() || s_bal.landed()) return false;
    out("refused: a balance abort is landing -- wait for `balance: landed`\r\n");
    return true;
}

static void balStop(Sink out, const char* why) {
    if (!s_bal.engaged()) return;
    s_bal.disengage();
    s_bal_dta = s_bal_dth = 0;
    s_bal_shown = balance::State::kOff;
    say(out, "balance off (%s)\r\n", why);
}

static void trimStop(Sink out, const char* why) {
    trackEnd(out, why);                     // whatever ends the trim ends a playing track
    const bool was = s_trim.engaged() || s_tres_bh >= 0;
    s_trim.stop();
    s_trim_dth = 0;
    s_trim_ramp = false;
    s_trim_shown = balance::TrimState::kOff;
    s_tres_bh = -1;
    s_tres_dt = 0;
    if (was) say(out, "trim off (%s)\r\n", why);
}

static bool trimLive() { return s_trim.engaged() || s_tres_bh >= 0; }

// Hand the running chain's correction to the residual (it keeps fading on its own hip) before a new
// chain begins. A residual still running is dropped first (two chains in one fade time: rare).
static void trimToResidual() {
    if (!s_trim.engaged() || s_trim_bh < 0) return;
    s_tres_bh = s_trim_bh;
    s_tres_ticks0 = s_trim_dth;
    s_tres_dt = s_trim_dth;
    s_tres_left_s = s_trim_cfg.fade_s * s_trim.fadeLeft();
    s_tres_since_s = 0.0f;
    s_trim.stop();
    s_trim_dth = 0;
}

static const int kBalDegX100 = 5730;    // 100 * 180/pi

// One 50 Hz evaluation. Updates the PI and the two correction offsets; once
// aborted, runs the open-loop abort sequence (the attitude is only read for the
// log -- no decision depends on it, so a dead IMU lands the foot just the same).
static void balTick(TickType_t now, Sink out) {
    if (!s_bal.engaged()) return;
    long dt_ms = static_cast<long>(pdTICKS_TO_MS(now - s_bal_last));
    if (dt_ms < 10) dt_ms = 10;
    if (dt_ms > 100) dt_ms = 100;
    const float dt_s = static_cast<float>(dt_ms) / 1000.0f;
    float roll = 0.0f;
    float rate = 0.0f;
    const bool have = balReadRoll(&roll, &rate);
    if (have) {
        s_bal_roll = roll;
        s_bal_rate = rate;
    }
    if (s_bal.state() == balance::State::kActive || s_bal.armed()) {
        if (have) s_bal.update(roll, dt_s, rate);
        else s_bal.imuFault();
    } else if (s_bal.aborted()) {
        s_bal.abortTick(dt_s);
    }
    s_bal_last = now;
    const long t_ms = static_cast<long>(pdTICKS_TO_MS(now - s_bal_t0));
    if (s_bal.state() != s_bal_shown) {
        if (s_bal_shown == balance::State::kArmed && s_bal.state() == balance::State::kActive) {
            say(out, "balance: lean past the arm threshold, PI starts, ref roll %+.2f deg\r\n",
                static_cast<double>(s_bal.ref() * 57.29578f));
        }
        s_bal_shown = s_bal.state();
        if (s_bal.aborted()) {
            s_bal_abort_ms = t_ms;
            s_bal_landed_ms = -1;
            s_bal_landed_said = false;
            if (s_bal_shown == balance::State::kAbortTip) {
                say(out, "balance ABORT (tip): roll err %+.2f deg past the %.1f deg limit, u was %+.2f deg\r\n",
                    static_cast<double>(s_bal.abortErr() * 57.29578f),
                    static_cast<double>(s_bal_cfg.abort_rad * 57.29578f),
                    static_cast<double>(s_bal.abortU() * 57.29578f));
            } else {
                say(out, "balance ABORT (IMU): no usable attitude/rate, u was %+.2f deg\r\n",
                    static_cast<double>(s_bal.abortU() * 57.29578f));
            }
            say(out, "balance abort: u fades over %.1f s, then the pose returns to the pre-lift pose over %.1f s; "
                "torque stays ON\r\n", static_cast<double>(s_bal_cfg.abort_decay_s),
                static_cast<double>(s_bal_cfg.abort_land_s));
        }
    }
    if (s_bal.landed() && !s_bal_landed_said) {
        s_bal_landed_said = true;
        s_bal_landed_ms = t_ms;
        say(out, "balance: landed (pre-lift pose, %ld ms after the abort), u 0, torque ON; "
            "next pose or `balance off` ends it\r\n", t_ms - s_bal_abort_ms);
    }
    s_bal_dta = balTicks(s_bal_ba, s_bal.ankle());
    s_bal_dth = balTicks(s_bal_bh, s_bal.hip());
    s_bal_log_odd = !s_bal_log_odd;
    if (s_bal_log_odd && s_bal_log_n < kBalLogMax) {
        const int i = s_bal_log_n++;
        s_bal_log_ms[i] = static_cast<uint16_t>(pdTICKS_TO_MS(now - s_bal_t0));
        s_bal_log_roll[i] = static_cast<int16_t>(s_bal_roll * static_cast<float>(kBalDegX100));
        s_bal_log_err[i] = static_cast<int16_t>(s_bal.err() * static_cast<float>(kBalDegX100));
        s_bal_log_u[i] = static_cast<int16_t>(s_bal.u() * static_cast<float>(kBalDegX100));
        float r10 = s_bal_rate * 572.9578f;      // 0.1 deg/s
        if (r10 > 32000.0f) r10 = 32000.0f;
        if (r10 < -32000.0f) r10 = -32000.0f;
        s_bal_log_rate[i] = static_cast<int16_t>(r10);
    }
}

// One 50 Hz evaluation of the stance trim and its residual. `ramp` = the current move's min-jerk
// progress (the chain's first move ramps the learned trim in; 1 after it).
static float trimDt(TickType_t now) {
    long dt_ms = static_cast<long>(pdTICKS_TO_MS(now - s_trim_last));
    if (dt_ms < 10) dt_ms = 10;
    if (dt_ms > 100) dt_ms = 100;
    s_trim_last = now;
    return static_cast<float>(dt_ms) / 1000.0f;
}

// the previous chain's residual fade
static void tresTick(float dt_s) {
    if (s_tres_bh < 0) return;
    s_tres_since_s += dt_s;
    const float k = s_tres_left_s > 0.0f ? 1.0f - s_tres_since_s / s_tres_left_s : 0.0f;
    if (k <= 1e-4f) {
        s_tres_bh = -1;
        s_tres_dt = 0;
    } else {
        s_tres_dt = static_cast<int32_t>(lroundf(k * static_cast<float>(s_tres_ticks0)));
    }
}

static void trimAnnounce(Sink out, bool quiet_fade);

static void trimTick(TickType_t now, float ramp, Sink out) {
    if (!trimLive()) return;
    const float dt_s = trimDt(now);
    tresTick(dt_s);
    if (!s_trim.engaged()) return;
    float roll = NAN;
    if (balReadRoll(&roll)) s_trim_roll = roll;
    s_trim.update(roll, dt_s, s_trim_ramp ? ramp : 1.0f);
    s_trim_dth = s_trim.engaged() ? balTicks(s_trim_bh, s_trim.hipJoint()) : 0;
    trimAnnounce(out, false);
}

// The trim's state changes for the operator: an abort (latched until the next `trim` read) and, on the
// pose path, the end of a fade. On a track every step fades, and its TS line says the rest.
static void trimAnnounce(Sink out, bool quiet_fade) {
    if (s_trim.state() != s_trim_shown) {
        const balance::TrimState was = s_trim_shown;
        s_trim_shown = s_trim.state();
        if (s_trim.aborted()) {
            s_trim_abort_latched = true;
            s_trim_abort_side = s_trim.side();
            s_trim_abort_err = s_trim.abortErr();
            s_trim_abort_imu = s_trim.state() == balance::TrimState::kAbortImu;
            say(out, "trim ABORT %c (%s): err %+.2f deg, hike %+.2f deg frozen, fades over %.1f s; the pose "
                "stream goes on (torque ON)\r\n", s_trim.side(), s_trim.state() == balance::TrimState::kAbortImu ? "IMU" : "tip",
                static_cast<double>(s_trim.abortErr() * 57.29578f), static_cast<double>(s_trim.hike() * 57.29578f),
                static_cast<double>(s_trim_cfg.fade_s));
        } else if (s_trim_shown == balance::TrimState::kOff && was != balance::TrimState::kOff && !quiet_fade) {
            say(out, "trim: faded out; learned T L %+.2f R %+.2f deg\r\n",
                static_cast<double>(s_trim.learned('L') * 57.29578f),
                static_cast<double>(s_trim.learned('R') * 57.29578f));
        }
    }
}

// One 50 Hz tick of a playing track (after the lead-in), `el_ms` into the stream: the targets into
// s_track_want, the support state from the phase into the trim, a TS line when a single support ended.
static void trackTick(TickType_t now, long el_ms, Sink out) {
    const float dt_s = trimDt(now);
    const uint32_t t_raw = s_trk->startTime() + static_cast<uint32_t>(el_ms - s_track_lead_ms);
    float roll = NAN, rate = NAN;
    if (balReadRoll(&roll, &rate)) s_trim_roll = roll;
    else { roll = NAN; rate = NAN; }
    // the lift gate owns the clock: the track time with the holds so far, parked at a gate frame while holding
    gaitplay::GateOut go;
    go.t_ms = s_gate.naturalMs(t_raw);
    if (s_trk->state() == gaitplay::State::kPlaying || s_trk->state() == gaitplay::State::kStopping) {
        gaitplay::GateIn gi;
        gi.wall_ms = static_cast<uint32_t>(el_ms);
        gi.t_raw_ms = t_raw;
        gi.roll_rad = roll;
        gi.rate_rad_s = rate;
        gi.have_gate = s_trk->gateAhead(s_gate.naturalMs(t_raw), &gi.t_gate_ms, &gi.side);
        go = s_gate.tick(gi);
        gateAnnounce(go, out);
        if (go.ev == gaitplay::GateEvt::kTimeout) {
            s_trk->abortToRest(go.t_ms);                // both feet down: the rest of the last step end, or hold
            s_track_shown = gaitplay::State::kResting;  // (no "step end" message for this one)
        }
    }
    const uint32_t t = go.t_ms;
    s_track_t = t;
    gaitplay::Sample smp;
    const gaitplay::State st = s_trk->sample(t, &smp);
    for (int j = 0; j < gaitplay::kJoints; ++j) {
        const int b = s_track_bus[j];
        bool hit = false;
        s_track_want[b] = clampTicks(obs::kBusServoId[b], smp.q[j], &hit);
        if (hit) ++s_track_clamps;
    }
    const bool playing = st == gaitplay::State::kPlaying || st == gaitplay::State::kStopping;
    if (playing && s_trk->queued() <= 1 && t >= s_trk->lastTime()) {
        if (!s_track_dry_said) {
            s_track_dry_said = true;
            say(out, "track: the queue ran dry mid-step at %lu ms -- holding the last frame (append whole steps)\r\n",
                static_cast<unsigned long>(t));
        }
    } else if (s_trk->queued() > 1) {
        s_track_dry_said = false;
    }
    if (st != s_track_shown) {
        if (st == gaitplay::State::kResting || (st == gaitplay::State::kDone && s_track_shown != gaitplay::State::kResting)) {
            say(out, "track: step end at %lu ms (%lu steps), %s\r\n", static_cast<unsigned long>(t),
                static_cast<unsigned long>(s_trk->steps()),
                s_trk->haveRest() ? "moving to its rest pose" : "no rest pose sent -- holding the step end");
        }
        s_track_shown = st;
    }
    if (!s_track_trim) return;
    const gaitplay::Support sup = playing ? gaitplay::supportFromPhase(smp.phi, smp.lift && !go.holding)   // parked: double support
                                          : gaitplay::Support{0, 0.0f, false};
    balance::SupportIn in;
    in.stance = sup.stance;
    in.progress = sup.progress;
    in.lowering = sup.lowering;
    const bool begins = s_track_drv.begins(in) && isfinite(roll);
    const int32_t g_next = s_gate_g;
    if (begins) {
        char nm[24];
        snprintf(nm, sizeof nm, "%c_hip_roll", in.stance);
        s_trim_bh = obs::busIndexOfName(nm);
    }
    balance::StepReport rep;
    if (s_track_drv.step(in, roll, dt_s, &rep)) {
        s_track_log[s_track_nsteps % kTrackStepLog] = rep;
        s_track_g[s_track_nsteps % kTrackStepLog] = s_gate_chain;
        ++s_track_nsteps;
        // TS <n> <stance> in <lean toward the swing foot> out <lean to the stance side> e <e> T <T> hike <hike>
        // (deg; e/T/hike at mid single support, the end of the raise) ok|ABORT
        char gbuf[16];
        say(out, "TS %lu %c in %.1f out %.1f e %+.1f T %+.1f hike %+.1f %s%s%s\r\n",
            static_cast<unsigned long>(s_track_nsteps), rep.stance, static_cast<double>(rep.lean_in * 57.29578f),
            static_cast<double>(rep.lean_out * 57.29578f), static_cast<double>(rep.e_mid * 57.29578f),
            static_cast<double>(rep.t_mid * 57.29578f), static_cast<double>(rep.hike_mid * 57.29578f),
            rep.aborted ? "ABORT" : "ok", rep.reverted ? " Tback" : "", gSuffix(gbuf, sizeof gbuf, s_gate_chain));
    }
    if (begins) {                          // the gate frame before the chain that just began
        s_gate_chain = g_next;
        s_gate_g = -1;
    }
    s_trim_dth = s_trim.engaged() ? balTicks(s_trim_bh, s_trim.hipJoint()) : 0;
    // the driver's residual (the last chain's fade, finishing on its own hip) rides the overlay's slot
    if (s_track_drv.residualSide() != 0) {
        char nm[24];
        snprintf(nm, sizeof nm, "%c_hip_roll", s_track_drv.residualSide());
        s_tres_bh = obs::busIndexOfName(nm);
        s_tres_dt = balTicks(s_tres_bh, s_track_drv.residualHip());
    } else {
        s_tres_bh = -1;
        s_tres_dt = 0;
    }
    trimAnnounce(out, true);
}

// Start the smooth streamer (poseTick) for the joints in `on`, from their
// CURRENT positions to tgt over dur_ms, with the default tuning. false = a
// servo did not answer (nothing written). With `from`, the move starts there
// instead (a balance continuation: the previous nominal targets, so the live
// correction keeps riding on top) and the last goal written is kept as is.
bool startSmooth(scsbus::Bus* bus, const int32_t* tgt, const bool* on,
                 long dur_ms, Sink out, const char* who,
                 const int32_t* from = nullptr) {
    trackEnd(out, who);                    // a new stream ends a playing track (`track play` sets it after)
    s_sw.on = false;                       // a new move ends a sweep
    for (int b = 0; b < obs::kNumBusJoints; ++b) {
        s_traj_on[b] = false;
        if (!on[b]) continue;
        if (from != nullptr) {
            s_traj_on[b] = true;
            s_traj_start[b] = from[b];
            s_traj_tgt[b] = tgt[b];
            s_traj_nom[b] = from[b];
            continue;
        }
        int32_t cur = tgt[b];
        if (bus->readPosition(obs::kBusServoId[b], cur) != scsbus::Status::kOk) {
            say(out, "%s: id %u did not answer -- no move\r\n", who,
                static_cast<unsigned>(obs::kBusServoId[b]));
            for (int k = 0; k < obs::kNumBusJoints; ++k) s_traj_on[k] = false;
            return false;
        }
        s_traj_on[b] = true;
        s_traj_start[b] = cur;
        s_traj_tgt[b] = tgt[b];
        s_traj_nom[b] = cur;
        s_traj_sent[b] = cur;
        s_traj_spd[b] = 15;
        s_traj_tsent[b] = xTaskGetTickCount();
    }
    s_traj_ms = dur_ms;
    s_traj_headroom = 1.0f;
    s_traj_acc = 0;
    s_traj_bigstep = 1;
    s_traj_minint_ms = 20;
    s_traj_zv_ms = 0;
    s_traj_floor = 15.0f;
    s_traj_t0 = xTaskGetTickCount();
    s_traj_last = s_traj_t0;
    s_traj_active = true;
    s_hold_pending = false;                // the way out of a hold; a refused move is not
    return true;
}

// `reg <id> <addr> [1|2]` -- READ a servo register (EEPROM or RAM), never
// write. Added 2026-09-03 to inspect PosP/PosD/PosI (21-23), dead zones
// (26/27) and acceleration (41) while chasing bench oscillation.
// `sread [reps] [id ...]` -- run the feedback SYNC READ `reps` times (default 50) over the
// given ids, in that order (default: every fitted servo, bus order), and report how often each
// id answered and the read time. Read-only. Added 2026-10-30: the flight recorder's 12-servo
// read waited out its full deadline (~37 ms) because id 11 missed about half the replies,
// although single reads of it never fail -- this finds out what the burst order does.
// `stepresp <id> <delta_ticks> [ms] [spd]` -- one servo's position step response, measured
// directly (Tom 2026-11-01, after the first policy stand flailed and the roll sweep showed the
// servos far slower/softer than the sim's): write ONE goal step (spd 0 = the servo's maximum, as
// the armed loop's goal writes are, minus its shaper), then read that servo's feedback block as
// fast as single reads allow for `ms` (default 300); then step back to where it started and record
// that too. No pose stream may be running; the other joints keep their last goals. Prints
// "SR <phase 0=out 1=back> <t_us> <pos - start> <speed> <load>".
void cmdStepResp(Sink out, int argc, char** argv) {
    if (fallLocked(out)) return;
    scsbus::Bus* bus = claimBus(out);
    if (!bus) return;
    if (argc < 3) { out("usage: stepresp <id> <delta_ticks> [ms 50-800] [spd steps/s, 0 = max]\r\n"); return; }
    const long id = num(argv[1], 0);
    long delta = num(argv[2], 0);
    long ms = argc >= 4 ? num(argv[3], 300) : 300;
    const long spd = argc >= 5 ? num(argv[4], 0) : 0;
    if (id < 1 || id > 253 || delta == 0) { out("stepresp: bad id/delta\r\n"); return; }
    if (delta > 80) delta = 80;
    if (delta < -80) delta = -80;           // <= 7 deg
    if (ms < 50) ms = 50;
    if (ms > 800) ms = 800;
    if (s_traj_active) { out("stepresp: a pose stream is running -- wait for it to finish\r\n"); return; }
    if (!torqueGate(bus, out, static_cast<uint8_t>(id))) return;
    balStop(out, "stepresp"); trimStop(out, "stepresp");
    holdNoHome(out);
    scsbus::Feedback fb{};
    if (bus->readFeedback(static_cast<uint8_t>(id), fb) != scsbus::Status::kOk) {
        say(out, "stepresp: id %ld did not answer\r\n", id);
        return;
    }
    const int32_t p0 = fb.position;
    constexpr int kMax = 500;
    static int32_t s_t[2][kMax], s_p[2][kMax], s_v[2][kMax], s_l[2][kMax];
    int n[2] = {0, 0};
    const uint8_t ids[1] = {static_cast<uint8_t>(id)};
    for (int ph = 0; ph < 2; ++ph) {
        const int32_t tgt[1] = {clampToJointRange(static_cast<uint8_t>(id), ph == 0 ? p0 + static_cast<int32_t>(delta) : p0, out)};
        const int64_t t0 = esp_timer_get_time();
        bus->syncWritePositions(ids, tgt, 1, 0, static_cast<uint16_t>(spd), 0);
        while (n[ph] < kMax) {
            const int64_t t = esp_timer_get_time() - t0;
            if (t > ms * 1000) break;
            if (bus->readFeedback(static_cast<uint8_t>(id), fb) == scsbus::Status::kOk) {
                s_t[ph][n[ph]] = static_cast<int32_t>(t);
                s_p[ph][n[ph]] = fb.position - p0;
                s_v[ph][n[ph]] = fb.speed;
                s_l[ph][n[ph]] = fb.load;
                ++n[ph];
            }
        }
    }
    say(out, "stepresp id %ld: start %ld, step %+ld ticks, %ld ms, spd %ld; %d + %d samples\r\n", id,
        static_cast<long>(p0), delta, ms, spd, n[0], n[1]);
    for (int ph = 0; ph < 2; ++ph)
        for (int k = 0; k < n[ph]; ++k)
            say(out, "SR %d %ld %ld %ld %ld\r\n", ph, static_cast<long>(s_t[ph][k]), static_cast<long>(s_p[ph][k]),
                static_cast<long>(s_v[ph][k]), static_cast<long>(s_l[ph][k]));
    out("stepresp end\r\n");
}

// `regw <id> <addr> <value>` -- WRITE one byte to a servo's RAM register (addr >= 40), for
// actuator experiments (2026-11-02: STS3215 vs STS3250 differ in undocumented regs 81/84/85/86;
// the STS3215 has ~70 ms dead time). RAM only: EEPROM (addr < 40) is refused, so nothing persists
// past a power cycle. Torque enable (40) and goal registers (42-47) are refused too -- use
// torque/move/pose. Bench only (claimBus); tether only (the Wi-Fi allowlist refuses it too).
void cmdRegw(Sink out, int argc, char** argv) {
    if (tetherOnly(out, "`regw` writes a servo register")) return;
    scsbus::Bus* bus = claimBus(out);
    if (!bus) return;
    if (argc < 4) { out("usage: regw <id> <addr 41|48-86 RAM> <value 0-255>   (RAM only, lost at power-off)\r\n"); return; }
    const long id = num(argv[1], 0), addr = num(argv[2], 0), val = num(argv[3], -1);
    if (id < 1 || id > 253 || val < 0 || val > 255) { out("regw: bad id/value\r\n"); return; }
    if (addr < 41 || (addr >= 42 && addr <= 47) || addr > 86) {
        out("regw: refused -- RAM 41 or 48..86 only (EEPROM, torque and goal registers are off limits)\r\n");
        return;
    }
    uint8_t before = 0;
    bus->readU8(static_cast<uint8_t>(id), static_cast<uint8_t>(addr), before);
    const scsbus::Status st = bus->writeU8(static_cast<uint8_t>(id), static_cast<uint8_t>(addr), static_cast<uint8_t>(val));
    uint8_t after = 0;
    bus->readU8(static_cast<uint8_t>(id), static_cast<uint8_t>(addr), after);
    say(out, "regw id %ld reg %ld: %u -> wrote %ld (%s) -> reads %u\r\n", id, addr, static_cast<unsigned>(before),
        val, statusName(st), static_cast<unsigned>(after));
}

void cmdSread(Sink out, int argc, char** argv) {
    scsbus::Bus* bus = claimBus(out);
    if (!bus) return;
    long reps = argc >= 2 ? num(argv[1], 50) : 50;
    if (reps < 1) reps = 1;
    if (reps > 500) reps = 500;
    uint8_t ids[obs::kNumBusJoints];
    size_t n = 0;
    if (argc >= 3) {
        for (int k = 2; k < argc && n < obs::kNumBusJoints; ++k) {
            const long id = num(argv[k], 0);
            if (id >= 1 && id <= 253) ids[n++] = static_cast<uint8_t>(id);
        }
    } else {
        const obs::Calibration& cal = robot::calibration();
        for (int b = 0; b < obs::kNumBusJoints; ++b)
            if (cal.fitted[b]) ids[n++] = obs::kBusServoId[b];
    }
    if (n == 0) { out("sread: no ids\r\n"); return; }
    scsbus::Feedback fb[obs::kNumBusJoints];
    bool ok[obs::kNumBusJoints];
    uint32_t cnt[obs::kNumBusJoints] = {};
    int64_t tsum = 0, tmax = 0;
    long full = 0;
    for (long r = 0; r < reps; ++r) {
        const int64_t t0 = esp_timer_get_time();
        bus->syncReadFeedback(ids, n, fb, ok);
        const int64_t dt = esp_timer_get_time() - t0;
        tsum += dt;
        if (dt > tmax) tmax = dt;
        bool all = true;
        for (size_t i = 0; i < n; ++i) {
            if (ok[i]) ++cnt[i]; else all = false;
        }
        if (all) ++full;
        vTaskDelay(pdMS_TO_TICKS(5));
    }
    say(out, "sread %ld x %u ids: all answered %ld/%ld, read mean %lld us max %lld us\r\n", reps,
        static_cast<unsigned>(n), full, reps, static_cast<long long>(tsum / reps),
        static_cast<long long>(tmax));
    for (size_t i = 0; i < n; ++i)
        say(out, "  #%u id %3u answered %lu/%ld\r\n", static_cast<unsigned>(i), ids[i],
            static_cast<unsigned long>(cnt[i]), reps);
}

void cmdReg(Sink out, int argc, char** argv) {
    scsbus::Bus* bus = claimBus(out);
    if (!bus) return;
    if (argc < 3) { out("usage: reg <id> <addr> [1|2]   (read-only)\r\n"); return; }
    const long id = num(argv[1]);
    const long addr = num(argv[2]);
    const long n = argc >= 4 ? num(argv[3], 1) : 1;
    if (id < 0 || id > 253 || addr < 0 || addr > 255) { out("bad id/addr\r\n"); return; }
    if (n == 2) {
        uint16_t v = 0;
        const scsbus::Status st = bus->readU16(static_cast<uint8_t>(id),
                                               static_cast<uint8_t>(addr), v);
        if (st != scsbus::Status::kOk) { say(out, "id %ld reg %ld: %s\r\n", id, addr, statusName(st)); return; }
        say(out, "id %ld reg %ld = %u (0x%04X)\r\n", id, addr, static_cast<unsigned>(v), static_cast<unsigned>(v));
    } else {
        uint8_t v = 0;
        const scsbus::Status st = bus->readU8(static_cast<uint8_t>(id),
                                              static_cast<uint8_t>(addr), v);
        if (st != scsbus::Status::kOk) { say(out, "id %ld reg %ld: %s\r\n", id, addr, statusName(st)); return; }
        say(out, "id %ld reg %ld = %u (0x%02X)\r\n", id, addr, static_cast<unsigned>(v), static_cast<unsigned>(v));
    }
}

void cmdPose(Sink out, int argc, char** argv) {
    // The whole pose in ONE broadcast SYNC WRITE -- the same frame the
    // control loop uses, so the servos latch their targets together instead
    // of rippling through separate `move`s. Two forms, told apart by how many
    // numbers lead the line:
    //   17 targets  every BUS joint, bus order (obs/bus_map.h kBusJointNames) (obs/bus_map.h);
    //   10 targets  the policy's joints, obs_spec order (L yaw, roll, pitch,
    //               knee, ankle, then R) -- the prototype's bench tools speak
    //               this one; the other servos are left alone.
    // Either may be followed by one plain number (the constant-speed form).
    // Targets for servos not fitted in `cal` are ignored, never sent.
    scsbus::Bus* bus = claimBus(out);
    if (!bus) return;
    if (balLanding(out) || fallLocked(out)) return;
    if (s_track_on) {
        out("pose: a gait track is playing -- `track stop` (ends at the next step end) or `track halt` first\r\n");
        return;
    }
    int nnum = 0;
    while (1 + nnum < argc && isNumber(argv[1 + nnum])) ++nnum;
    int ntgt = 0;
    bool bus_form = false;
    if (nnum == obs::kNumBusJoints || nnum == obs::kNumBusJoints + 1) {
        ntgt = obs::kNumBusJoints;
        bus_form = true;
    } else if (obs::kNumJoints != obs::kNumBusJoints &&
               (nnum == obs::kNumJoints || nnum == obs::kNumJoints + 1)) {
        ntgt = obs::kNumJoints;
    } else {
        say(out, "usage: pose <%d ticks, bus order, kBusJointNames 1..%d> [s<ms>|t<ms>|"
            "steps/s] [tokens]\r\n", obs::kNumBusJoints, obs::kNumBusJoints);
        say(out, "       pose <%d ticks, policy order: L yaw,roll,pitch,knee,"
            "ankle then R> [...]\r\n", obs::kNumJoints);
        return;
    }
    const obs::Calibration& cal = robot::calibration();
    int32_t tgt[obs::kNumBusJoints] = {};
    bool on[obs::kNumBusJoints] = {};
    int nmove = 0, skipped = 0;
    for (int i = 0; i < ntgt; ++i) {
        const long t = num(argv[1 + i]);
        if (t < 0 || t > 4095) {
            say(out, "arg %d: ticks must be 0-4095 (2048 == middle)\r\n",
                i + 1);
            return;
        }
        const int b = bus_form ? i : obs::policyToBus(i);
        if (b < 0 || b >= obs::kNumBusJoints) continue;
        if (!cal.fitted[b]) {
            ++skipped;
            continue;
        }
        tgt[b] = clampToJointRange(obs::kBusServoId[b],
                                   static_cast<int32_t>(t), out);
        on[b] = true;
        ++nmove;
    }
    if (skipped) {
        say(out, "pose: %d target(s) for servos not fitted in `cal` -- "
            "ignored\r\n", skipped);
    }
    if (nmove == 0) {
        out("pose: no fitted servo to move\r\n");
        return;
    }
    // Gate on every servo BEFORE the first byte hits the wire: this is one
    // broadcast frame, so there is no such thing as moving only the safe
    // ones.
    for (int b = 0; b < obs::kNumBusJoints; ++b) {
        if (on[b] && !torqueGate(bus, out, obs::kBusServoId[b])) return;
    }
    // Bench default is a GENTLE sweep (~0.9 rad/s), not the servo's max --
    // a hand-typed pose with a typo shouldn't snap a limb across its range.
    // An explicit 0 asks for unlimited, same convention as `move`.
    // UNISON mode (2026-09-03, Tom: "the ankle/hip servos move, then the
    // knees catch up -- all three should move in unison to stay balanced"):
    // a trailing `t<ms>` gives every servo its OWN speed from its own
    // distance, so all of them arrive together, instead of one speed for all.
    const char* last = argc >= 2 + ntgt ? argv[1 + ntgt] : nullptr;
    // DEFAULT IS SMOOTH (Tom 2026-09-03: "if a position is commanded, the
    // controller should take it there smoothly"): with no mode argument the
    // duration comes from the longest move at 300 steps/s (>= 1 s). A
    // trailing number keeps the legacy constant-speed slew, t<ms> the
    // unison mode, s<ms> an explicit smooth duration.
    const bool smooth = (last == nullptr) || last[0] == 's' || last[0] == 'B' || last[0] == 'S';
    // B<L|R>: closed-loop roll balance on that STANCE leg (see balTick). Parsed
    // and checked BEFORE anything moves; any problem refuses the whole pose.
    int bal_side = 0, bal_idx = -1;
    bool bal_cont = false;      // same-side B on an active balance: continue it (balance::continues)
    // Default: the PI is LIVE through the move (hw 10-30: the lift-phase lean is real -- the 10-25 one-leg-stand
    // protocol held 6/6 live, while ARMED let the robot roll onto the lifted foot). `A<deg>` opts into ARMED
    // (roll_pi.h) with that early-start lean (A0 = only at the move end); `l` is accepted and means live.
    bool bal_live = true;
    float bal_arm_deg = -1.0f;
    float bal_ref = 0.0f;
    // S<L|R>[h]: the stance-hip trim (stance_trim.h; see trimTick). Parsed and checked here too.
    int trim_side = 0, trim_idx = -1;
    bool trim_hold = false;
    for (int k = 1 + ntgt; k < argc; ++k) {
        if (argv[k][0] == 'B') bal_idx = k;
        if (argv[k][0] == 'l' && argv[k][1] == 0) bal_live = true;
        if (argv[k][0] == 'A') { bal_arm_deg = strtof(argv[k] + 1, nullptr); bal_live = false; }
        if (argv[k][0] == 'S') trim_idx = k;
    }
    if (trim_idx >= 0) {
        const char* a = argv[trim_idx];
        trim_side = a[1];
        trim_hold = a[2] == 'h';
        if ((trim_side != 'L' && trim_side != 'R') || (a[2] != 0 && !(a[2] == 'h' && a[3] == 0))) {
            out("pose S<L|R>[h]: name the STANCE leg, e.g. SL (closed) or SLh (hold, the lowering)\r\n");
            return;
        }
        if (bal_idx >= 0) {
            out("pose: B<L|R> and S<L|R> are two balance modes -- one per pose\r\n");
            return;
        }
        if (!smooth) {
            out("pose S: the trim needs the smooth form (default or s<ms>), not t<ms> or a speed\r\n");
            return;
        }
        char nm[24];
        snprintf(nm, sizeof nm, "%c_hip_roll", trim_side);
        const int bh = obs::busIndexOfName(nm);
        if (bh < 0 || !on[bh]) {
            say(out, "pose S%c: the %c hip roll must be fitted and in this pose (use the %d-target bus form)\r\n",
                trim_side, trim_side, obs::kNumBusJoints);
            return;
        }
        static const char* const kLegs[12] = {"L_hip_yaw", "L_hip_roll", "L_hip_pitch", "L_knee", "L_ankle",
                                              "L_ankle_roll", "R_hip_yaw", "R_hip_roll", "R_hip_pitch",
                                              "R_knee", "R_ankle", "R_ankle_roll"};
        for (const char* leg : kLegs) {
            const int b = obs::busIndexOfName(leg);
            if (b < 0 || !on[b]) {
                say(out, "pose S%c: an S pose must carry all 12 leg joints (the %d-target bus form); "
                    "missing %s -- not moving\r\n", trim_side, obs::kNumBusJoints, leg);
                return;
            }
        }
        const char* bad = balance::validateTrim(s_trim_cfg);
        if (bad) {
            say(out, "pose S%c: trim gains refused (%s) -- fix with `trim set`\r\n", trim_side, bad);
            return;
        }
    }
    // a pose while a trim correction is live starts from the stream's NOMINAL targets (the correction
    // rides on them), which needs every joint of this pose in the running stream
    bool trim_from = false;
    if (smooth && bal_idx < 0 && trimLive()) {
        bool all = true;
        for (int b = 0; b < obs::kNumBusJoints; ++b) {
            if (on[b] && !s_traj_on[b]) all = false;
        }
        if (all) trim_from = true;
        else trimStop(out, "this pose moves a joint the stream did not have");
    }
    if (bal_idx >= 0) trimStop(out, "B pose");
    // a new chain: S on no chain, on the other side, or after the chain has begun fading / aborted
    const bool trim_new = trim_idx >= 0 && !trim_hold &&
        !(s_trim.side() == trim_side &&
          (s_trim.state() == balance::TrimState::kClosed || s_trim.state() == balance::TrimState::kHold));
    if (trim_idx >= 0 && trim_hold &&
        !(s_trim.side() == trim_side &&
          (s_trim.state() == balance::TrimState::kClosed || s_trim.state() == balance::TrimState::kHold))) {
        // no live chain on that side (aborted, faded, never begun): no correction and no chain -- no fresh
        // reference at an already tilted roll, no T ramp. The pose runs as a plain pose (a live chain on
        // the other side fades, as for any pose without S).
        say(out, "pose S%ch: no %c-stance trim chain is live -- moving with no trim\r\n", trim_side, trim_side);
        trim_idx = -1;
        trim_hold = false;
    }
    float trim_ref = 0.0f;
    if (trim_new) {
        float sum = 0.0f;
        for (int i = 0; i < 5; ++i) {
            float r = 0.0f;
            if (!balReadRoll(&r)) {
                out("pose S: no fresh IMU attitude (`imu` to check) -- not moving\r\n");
                return;
            }
            sum += r;
            vTaskDelay(pdMS_TO_TICKS(6));
        }
        trim_ref = sum / 5.0f;
    }
    if (bal_idx >= 0) {
        bal_side = argv[bal_idx][1];
        if (!smooth) {
            out("pose B: balance needs the smooth form (default or s<ms>), not t<ms> or a speed\r\n");
            return;
        }
        if ((bal_side != 'L' && bal_side != 'R') || argv[bal_idx][2] != 0) {
            out("pose B<L|R>: name the STANCE leg, e.g. BL (left foot down, right foot free)\r\n");
            return;
        }
        char nm[24];
        snprintf(nm, sizeof nm, "%c_ankle_roll", bal_side);
        const int ba = obs::busIndexOfName(nm);
        snprintf(nm, sizeof nm, "%c_hip_roll", bal_side);
        const int bh = obs::busIndexOfName(nm);
        if (ba < 0 || bh < 0 || !on[ba] || !on[bh]) {
            say(out, "pose B%c: the %c ankle roll and hip roll must be fitted and in this pose "
                "(use the %d-target bus form)\r\n", bal_side, bal_side, obs::kNumBusJoints);
            return;
        }
        const char* bad = balance::validate(s_bal_cfg);
        if (bad) {
            say(out, "pose B%c: balance gains refused (%s) -- fix with `balance set`\r\n", bal_side, bad);
            return;
        }
        s_bal_ba = ba;      // unchanged on a continuation (same side)
        s_bal_bh = bh;
        bal_cont = balance::continues(s_bal.state(), s_bal_side, static_cast<char>(bal_side),
                                      s_traj_on, on, obs::kNumBusJoints);
    }
    if (bal_idx >= 0 && !bal_cont) {
        // reference roll = mean of a few fresh samples at the pose the robot is IN
        float sum = 0.0f;
        for (int i = 0; i < 5; ++i) {
            float r = 0.0f;
            if (!balReadRoll(&r)) {
                out("pose B: no fresh IMU attitude (`imu` to check) -- not moving\r\n");
                return;
            }
            sum += r;
            vTaskDelay(pdMS_TO_TICKS(6));
        }
        bal_ref = sum / 5.0f;
        if (fabsf(bal_ref) > 0.5f * s_bal_cfg.abort_rad) {
            say(out, "pose B: torso roll %+.1f deg is more than half the abort limit from level -- not engaging\r\n",
                static_cast<double>(bal_ref * 57.29578f));
            return;
        }
    }
    if (smooth) {
        long ms = 0;
        if (last && last[0] == 's') {
            ms = num(last + 1, 3000);
        } else {
            int32_t worst = 0;
            for (int b = 0; b < obs::kNumBusJoints; ++b) {
                if (!on[b]) continue;
                int32_t cur = tgt[b];
                if (bus->readPosition(obs::kBusServoId[b], cur) ==
                    scsbus::Status::kOk) {
                    const int32_t d = cur > tgt[b] ? cur - tgt[b] : tgt[b] - cur;
                    if (d > worst) worst = d;
                }
            }
            ms = (worst * 1000L) / 300L;
            if (ms < 1000) ms = 1000;
        }
        if (ms < 200 || ms > 20000) {
            out("pose s<ms>: duration must be 200-20000 ms\r\n");
            return;
        }
        if (bal_cont || trim_from) {
            // the previous stream's nominal targets as of its last tick (mid-move
            // or holding), copied before startSmooth overwrites them
            int32_t from[obs::kNumBusJoints];
            memcpy(from, s_traj_nom, sizeof from);
            if (!bal_cont) balStop(out, "new pose");
            if (!startSmooth(bus, tgt, on, ms, out, "pose", from)) return;
            s_bal_hold_said = false;
        } else {
            balStop(out, "new pose");
            if (!startSmooth(bus, tgt, on, ms, out, "pose")) return;
        }
        // the trim chain, now that the move is under way
        if (trim_new) {
            trimToResidual();                 // a previous chain's correction keeps fading on its own hip
            char nm[24];
            snprintf(nm, sizeof nm, "%c_hip_roll", trim_side);
            s_trim_bh = obs::busIndexOfName(nm);
            s_trim.configure(s_trim_cfg);
            s_trim.begin(static_cast<char>(trim_side), trim_ref);
            s_trim_ramp = true;
            s_trim_last = xTaskGetTickCount();
            s_trim_roll = trim_ref;
            s_trim_dth = 0;
            s_trim_clamps = 0;
            s_trim_shown = s_trim.state();
            say(out, "trim ON, %c stance: ref roll %+.2f deg, learned T %+.2f deg ramps in over this move; "
                "kp %.2f ki %.2f lim %.1f\r\n", trim_side, static_cast<double>(trim_ref * 57.29578f),
                static_cast<double>(s_trim.learned(static_cast<char>(trim_side)) * 57.29578f),
                static_cast<double>(s_trim_cfg.kp), static_cast<double>(s_trim_cfg.ki),
                static_cast<double>(s_trim_cfg.lim_rad * 57.29578f));
        } else if (trim_idx >= 0 && trim_hold) {
            s_trim.hold();
            s_trim_ramp = false;
            s_trim_shown = s_trim.state();
            say(out, "trim HOLD, %c stance: hike %+.2f deg frozen\r\n", trim_side,
                static_cast<double>(s_trim.hike() * 57.29578f));
        } else if (trim_idx >= 0) {
            s_trim.resume();
            s_trim_ramp = false;
            s_trim_shown = s_trim.state();
        } else if (s_trim.state() == balance::TrimState::kClosed || s_trim.state() == balance::TrimState::kHold) {
            s_trim.release();
            s_trim_ramp = false;
            s_trim_shown = s_trim.state();
            say(out, "trim FADE: hike %+.2f deg goes to 0 over %.1f s on this move\r\n",
                static_cast<double>(s_trim.hike() * 57.29578f), static_cast<double>(s_trim_cfg.fade_s));
        }
        if (bal_idx >= 0 && !bal_cont) {
            memcpy(s_bal_home, s_traj_start, sizeof s_bal_home);
            balance::Config bc = s_bal_cfg;
            if (bal_arm_deg >= 0.0f) bc.arm_start_rad = bal_arm_deg / 57.29578f;
            if (balance::validate(bc) != nullptr) bc.arm_start_rad = s_bal_cfg.arm_start_rad;
            s_bal.configure(bc);
            if (bal_live) s_bal.engage(bal_ref);
            else s_bal.arm(bal_ref);        // the PI starts when this move ends (roll_pi.h ARMED)
            s_bal_side = static_cast<char>(bal_side);
            s_bal_last = xTaskGetTickCount();
            s_bal_t0 = s_bal_last;
            s_bal_shown = s_bal.state();
            s_bal_roll = bal_ref;
            s_bal_rate = 0.0f;
            s_bal_dta = s_bal_dth = 0;
            s_bal_clamps = 0;
            s_bal_log_n = 0;
            s_bal_hold_said = false;
            s_bal_landed_said = false;
            s_bal_abort_ms = s_bal_landed_ms = -1;
            memset(s_bal_from_set, 0, sizeof s_bal_from_set);
        }
        // optional tuning tokens after s<ms>: h<pct> speed headroom (servo
        // speed = profile speed x pct/100; <100 keeps the servo running
        // continuously behind the stream instead of stop-starting at 50 Hz),
        // a<n> servo acceleration register (100 steps/s^2 per LSB, 0 = max).
        s_trace_id = 0;
        for (int k = 1 + ntgt; k < argc; ++k) {
            if (argv[k][0] == 's' || argv[k][0] == 'B' || argv[k][0] == 'A' || argv[k][0] == 'S' ||
                (argv[k][0] == 'l' && argv[k][1] == 0)) continue;
            if (argv[k][0] == 'h') {
                long pct = num(argv[k] + 1, 90);
                if (pct < 30) pct = 30;
                if (pct > 300) pct = 300;
                s_traj_headroom = static_cast<float>(pct) / 100.0f;
            } else if (argv[k][0] == 'a') {
                long a = num(argv[k] + 1, 0);
                if (a < 0) a = 0;
                if (a > 254) a = 254;
                s_traj_acc = static_cast<uint8_t>(a);
            } else if (argv[k][0] == 'b') {          // b<ticks>: big-step threshold
                long b = num(argv[k] + 1, 4);
                if (b < 1) b = 1;
                if (b > 64) b = 64;
                s_traj_bigstep = static_cast<int32_t>(b);
            } else if (argv[k][0] == 'T') {          // T<id>: trace this servo
                const long id = num(argv[k] + 1, 0);
                if (id >= 1 && id <= 253) s_trace_id = static_cast<uint8_t>(id);
            } else if (argv[k][0] == 'f') {          // f<steps/s>: speed floor
                const long f = num(argv[k] + 1, 15);
                if (f >= 5 && f <= 500) s_traj_floor = static_cast<float>(f);
            } else if (argv[k][0] == 'z') {          // z<tenths Hz>: ZV shaper at that mode
                const long t = num(argv[k] + 1, 25);
                if (t >= 5 && t <= 200) s_traj_zv_ms = 5000L / t;   // half period, ms
            } else if (argv[k][0] == 'i') {          // i<ms>: min interval between small writes
                long iv = num(argv[k] + 1, 100);
                if (iv < 20) iv = 20;
                if (iv > 1000) iv = 1000;
                s_traj_minint_ms = iv;
            }
        }
        s_trace_n = 0;
        s_trace_on = s_trace_id != 0;
        s_trace_until = s_traj_t0 + pdMS_TO_TICKS(ms + s_traj_zv_ms + kTraceTailMs);
        say(out, "pose -> %d joints, SMOOTH minimum-jerk over %ld ms (speed x%.2f, "
                 "acc %u, step %ld ticks / %ld ms, ZV %ld ms): streaming\r\n",
            nmove, ms, static_cast<double>(s_traj_headroom),
            static_cast<unsigned>(s_traj_acc), static_cast<long>(s_traj_bigstep),
            s_traj_minint_ms, s_traj_zv_ms);
        if (bal_cont) {
            say(out, "balance CONTINUES, %c stance: ref roll %+.2f deg kept, I %+.4f, u %+.2f deg riding on the "
                "new move (from the last nominal targets); an abort lands on the pose the chain began from\r\n",
                bal_side, static_cast<double>(s_bal.ref() * 57.29578f),
                static_cast<double>(s_bal.integral()),
                static_cast<double>(s_bal.u() * 57.29578f));
        } else if (bal_idx >= 0) {
            say(out, "balance ON, %c stance: ref roll %+.2f deg, kp %.2f ki %.2f kd %.3f ankle x%+.2f hip x%+.2f, "
                "clamp %.1f deg, abort %.1f deg -- holds after the move; any other command ends it\r\n",
                bal_side, static_cast<double>(bal_ref * 57.29578f),
                static_cast<double>(s_bal_cfg.kp), static_cast<double>(s_bal_cfg.ki),
                static_cast<double>(s_bal_cfg.kd), static_cast<double>(s_bal_cfg.ka), static_cast<double>(s_bal_cfg.kh),
                static_cast<double>(s_bal_cfg.clamp_rad * 57.29578f),
                static_cast<double>(s_bal_cfg.abort_rad * 57.29578f));
            if (bal_live) {
                out("balance LIVE through the move (default; `A<deg>` = ARMED)\r\n");
            } else {
                say(out, "balance ARMED: u 0 until the move ends or the lean passes %.1f deg, then the PI starts there\r\n",
                    static_cast<double>(s_bal.config().arm_start_rad * 57.29578f));
            }
        }
        return;
    }
    // The two single-frame forms write the moved joints only.
    balStop(out, "new pose");
    trimStop(out, "new pose (not the smooth form)");
    uint8_t ids[obs::kNumBusJoints];
    int32_t steps[obs::kNumBusJoints];
    int n = 0;
    for (int b = 0; b < obs::kNumBusJoints; ++b) {
        if (!on[b]) continue;
        ids[n] = obs::kBusServoId[b];
        steps[n] = tgt[b];
        ++n;
    }
    if (last && last[0] == 't') {
        uint16_t spds[obs::kNumBusJoints] = {};
        const long ms = num(last + 1, 2000);
        if (ms < 100 || ms > 20000) {
            out("pose t<ms>: duration must be 100-20000 ms\r\n");
            return;
        }
        long lo = 100000, hi = 0;
        for (int k = 0; k < n; ++k) {
            int32_t cur = steps[k];
            if (bus->readPosition(ids[k], cur) != scsbus::Status::kOk) {
                say(out, "id %u did not answer -- no unison pose\r\n", ids[k]);
                return;
            }
            const long d = cur > steps[k] ? cur - steps[k] : steps[k] - cur;
            long v = (d * 1000L) / ms;
            if (v < 10) v = 10;          // 0 means unlimited on the wire
            if (v > 3400) v = 3400;
            spds[k] = static_cast<uint16_t>(v);
            if (v < lo) lo = v;
            if (v > hi) hi = v;
        }
        const scsbus::Status st = bus->syncWritePositions(
            ids, steps, spds, static_cast<size_t>(n), 0);
        if (st == scsbus::Status::kOk) s_hold_pending = false;
        say(out, "pose -> %d joints in UNISON over %ld ms (speeds %ld..%ld "
                 "steps/s): %s\r\n",
            n, ms, lo, hi, statusName(st));
        return;
    }
    const long spd = last ? num(last, 600) : 600;
    const scsbus::Status st = bus->syncWritePositions(
        ids, steps, static_cast<size_t>(n), 0, static_cast<uint16_t>(spd), 0);
    if (st == scsbus::Status::kOk) s_hold_pending = false;
    say(out, "pose -> %d joints, spd %ld: %s\r\n", n, spd, statusName(st));
}

// -- reset the servos ------------------------------------------------------
// `home`: every joint to its HOME angle (home_pose.h kHomeDeg) -- the
// standing pose, which is plant 0 and so the calibrated zero for the legs and
// the neck, with the arms folded (the elbows at their -100 deg fold stop;
// Tom 2026-11-29, #368) -- in one gentle broadcast frame.
//
// This is the one bench command that deliberately turns torque ON before it
// writes a goal, and that needs saying plainly, because everything else here
// refuses to (torqueGate above, and the feet that paid for it on 2026-08-02).
// The difference is intent. torqueGate exists to stop a goal write from
// SILENTLY becoming motion; this command IS the motion, asked for by name, by
// an operator who wants a heap of robot back on its feet. The states it is
// most useful in -- E-stopped, fallen, benched after a run -- are exactly the
// states where torque is off and a plain `pose` would be refused.
//
// So the safety is bought elsewhere, four ways:
//   * NO CALIBRATION, NO HOME. Default zeros are 2048 everywhere, the
//     raw-middle pose that broke the feet. Same gate as `run` (cmdMode).
//   * A CALIBRATION THAT FITS THE BODY. A leg or the neck whose range crosses
//     the encoder's seam, or that reads farther from home than its travel
//     allows (cal_guard.h: a servo turned half round since it was zeroed,
//     #454), refuses the move and names the joint, before torque goes on.
//     `home force` (tether only) skips this check. `run` asks the same
//     (armRefused).
//   * The targets are clamped to the measured mechanical envelope, like
//     every other bench write (clampToJointRange).
//   * It slews SLOWLY -- 300 steps/s, ~0.45 rad/s, half of `pose`'s already
//     gentle bench default -- because the robot may be lying in a pose the
//     move has to walk out of, and because a slow limb is one a hand can
//     catch.
// After the slew the routine takes up the hip-roll PLAY once per zeroing
// (Tom 2026-09-13: "the feet often end up touching together ... roll each
// hip a few degrees out and back ... this is for zeroing only, due to play
// in the servos"): left hip abducted kHomeWiggleDeg and back, then the
// right, each a short smooth move, so both rolls arrive at zero from the
// outside and the slop sits on the feet-apart side. Then the readback, and
// then torque is RELEASED (Tom 2026-09-13: "always release torque ...
// zeroing the servos implies released torque"). Gear friction holds the
// stand (Tom 2026-09-05); arming re-engages torque.
// Returns the verdict, because over the radio `out` is a tether nobody is
// holding: linkHome puts what this returns into the beacon. Every early exit
// below is a REASON, not a silence.
// Pending readback after a home: the slew deadline and the targets written.
// Touched only by the housekeeping task (typed `home`, linkHome and
// homeVerify all run there), so plain statics.
static bool s_home_pending = false;
static TickType_t s_home_deadline = 0;
static int32_t s_home_tgt[obs::kNumBusJoints];
static bool s_home_on[obs::kNumBusJoints];
constexpr int32_t kHomeTolTicks = 12;      // ~1 deg: the servo's own deadband is ~3
// The play take-up after the slew: stage 0 = slewing to zero, then L out,
// L back, R out, R back (1..4), then the readback + release.
static int s_home_stage = 0;
constexpr float kHomeWiggleDeg = 5.0f;     // abduction per hip; 5 deg measured 2026-09-13 (loads <= 88, pelvis level)
constexpr long kHomeWiggleMs = 600L;       // per move (smooth), + settle before the next
constexpr long kHomeWiggleSettleMs = 250L;
// The hip rolls, by joint name (obs/bus_map.h), not by servo ID.
constexpr int kBusLRoll = obs::busIndexOfName("L_hip_roll"),
              kBusRRoll = obs::busIndexOfName("R_hip_roll");
static_assert(kBusLRoll >= 0 && kBusRRoll >= 0, "hip rolls must be on the bus");

// Print every joint whose stored zero puts its range across the encoder's seam
// (cal_guard.h), and return how many there are.
static int saySeamFaults(Sink out, const obs::Calibration& cal) {
    for (int b = 0; b < obs::kNumBusJoints; ++b) {
        if (!robot::calAcrossSeam(b, cal)) continue;
        int32_t lo = 0, hi = 0;
        robot::envelopeOnEncoder(b, cal.zero_steps[b], cal.dir[b], lo, hi);
        say(out, "  %s (id %d) zero %ld: range %ld..%ld crosses the encoder's 0/4095 seam\r\n",
            obs::kBusJointNames[b], obs::kBusServoId[b],
            static_cast<long>(cal.zero_steps[b]), static_cast<long>(lo), static_cast<long>(hi));
    }
    return robot::calSeamFaults(cal);
}

// True, and said, if joint b's reading is too far from home for the calibration.
static bool sayTooFar(Sink out, int b, const obs::Calibration& cal, int32_t cur) {
    if (robot::calReadingFits(b, cal, cur)) return false;
    const int32_t home = robot::homeSteps(b, cal);
    const int32_t d = cur > home ? cur - home : home - cur;
    say(out, "  %s (id %d) reads %ld, %.0f deg from home at %ld "
        "(at most %.0f is plausible)\r\n",
        obs::kBusJointNames[b], obs::kBusServoId[b],
        static_cast<long>(cur), static_cast<double>(d) * 360.0 / 4096.0,
        static_cast<long>(home),
        static_cast<double>(robot::homeMoveLimitTicks(b)) * 360.0 / 4096.0);
    return true;
}

// `home` and `run` refused for the joints printed above.
static void sayMisfit(Sink out, int n, const char* forced) {
    say(out, "REFUSED: the calibration does not fit %d joint(s)\r\n", n);
    out("  A servo turned, or a horn refitted? Hold the robot at the stand, "
        "torque off; `middle <id>` and `cal zero <joint>` for each joint above, "
        "then `cal save`. ");
    say(out, "`%s` skips this check\r\n", forced);
}

linkproto::ArmResult homeAll(Sink out, long spd, bool force = false) {
    s_home_pending = false;
    balStop(out, "home"); trimStop(out, "home");
    scsbus::Bus* bus = claimBus(out);
    if (!bus) return linkproto::ArmResult::kHomeBusFailed;
    if (!robot::g_cal_from_nvs) {
        out("REFUSED: no as-built calibration in NVS, so \"zero\" here means "
            "2048 on every joint -- the raw-middle pose that broke the feet, "
            "not a stand. Run the `cal` workflow first.\r\n");
        return linkproto::ArmResult::kHomeNoCal;
    }
    // The pack guard outranks the link everywhere else (ctrl_task's safety
    // block), so it outranks this too: a flat pack is exactly when powering
    // the servos to hold a stand is the wrong answer, and unlike the E-stop
    // this latch is the ROBOT's, not the operator's, to clear.
    if (robot::battGuard().latched()) {
        out("REFUSED: the pack under-voltage guard has torque latched off. "
            "Swap the pack, then `batt reset` -- see `batt`.\r\n");
        return linkproto::ArmResult::kHomeLowBatt;
    }
    // Every FITTED bus joint to its home angle -- the legs, and on the robot
    // the ankle rolls and the neck, at their calibrated zero; the arms folded.
    const obs::Calibration& cal = robot::calibration();
    int misfits = force ? 0 : saySeamFaults(out, cal);
    int32_t tgt[obs::kNumBusJoints] = {};
    int n = 0;
    for (int b = 0; b < obs::kNumBusJoints; ++b) {
        s_home_on[b] = cal.fitted[b] != 0;
        if (!s_home_on[b]) continue;
        tgt[b] = clampToJointRange(obs::kBusServoId[b], robot::homeSteps(b, cal), out);
        ++n;
    }
    // How far is the longest move? Sets the readback deadline: the write is
    // a broadcast with no reply, and on 2026-09-02 one "ok" moved nothing,
    // so the verdict now waits for the joints to actually get there. Read
    // before torque goes on: a joint too far from home refuses the move.
    int32_t worst = 0;
    for (int b = 0; b < obs::kNumBusJoints; ++b) {
        if (!s_home_on[b]) continue;
        int32_t cur = 0;
        if (bus->readPosition(obs::kBusServoId[b], cur) != scsbus::Status::kOk) {
            worst = 4096;             // unknown start: allow the full slew
            continue;
        }
        const int32_t d = cur > tgt[b] ? cur - tgt[b] : tgt[b] - cur;
        if (d > worst) worst = d;
        // A joint across the seam is already counted: one fault per joint.
        if (!force && !robot::calAcrossSeam(b, cal) && sayTooFar(out, b, cal, cur)) ++misfits;
    }
    if (misfits > 0) {
        sayMisfit(out, misfits, "home force");
        return linkproto::ArmResult::kHomeNoCal;
    }
    // Torque first, then the goal -- the explicit two-step, just with both
    // halves on one line because that is what was asked for. Broadcast, so
    // there is no window in which half the robot is holding and half is not.
    const scsbus::Status ts = bus->torqueEnable(scsbus::kBroadcastId, true);
    if (ts != scsbus::Status::kOk) {
        say(out, "torque enable failed (%s) -- not writing goals\r\n",
            statusName(ts));
        return linkproto::ArmResult::kHomeBusFailed;
    }
    // The move itself is the smooth streamer (poseTick): a minimum-jerk
    // profile no faster than the old constant `spd` on the longest joint,
    // and never shorter than 1.5 s. The old constant-speed home rang the
    // structure at 1.0 rad/s of torso rate from a 20 deg crouch (2026-09-03);
    // the streamed pose family measured <= 0.05.
    long dur_ms = spd > 0 ? (worst * 1000L) / spd : 1500L;
    if (dur_ms < 2500L) dur_ms = 2500L;      // gentle: the crouch runs rang least at >= 3 s
    if (dur_ms > 8000L) dur_ms = 8000L;
    if (!startSmooth(bus, tgt, s_home_on, dur_ms, out, "home")) {
        return linkproto::ArmResult::kHomeBusFailed;
    }
    say(out, "home -> %d joints to the home pose, SMOOTH over %ld ms "
             "(worst move %ld ticks): streaming\r\n",
        n, dur_ms, static_cast<long>(worst));
    const long slew_ms = dur_ms + 700L;
    memcpy(s_home_tgt, tgt, sizeof s_home_tgt);
    s_home_deadline = xTaskGetTickCount() + pdMS_TO_TICKS(slew_ms);
    // The play take-up needs both hip rolls; a robot without them fitted
    // goes straight to the readback.
    s_home_stage = (s_home_on[kBusLRoll] && s_home_on[kBusRRoll]) ? 0 : 4;
    s_home_pending = true;
    if (s_home_stage == 0) {
        say(out, "  then hips out/back %.0f deg each (play take-up), readback, "
            "release\r\n", static_cast<double>(kHomeWiggleDeg));
    }
    return linkproto::ArmResult::kHomePending;
}


#if BIMO_POWER_LITE
// -- the power-lite rail (main/power_rail.h, components/railguard) -------------
// Housekeeping's half. ctrl owns the state machine; these ask it, wait, and say why.
//
// `rail on` stays on until `rail off`, `bench` or a drop, for bench work (`scan`,
// `cal`, `pose`). A rail that an arm or a home powered goes off again with its
// reason for being on.
static bool s_rail_typed = false;

// Power the rail for the command in hand. True with the bus up; `powered` is set if
// this call closed K1. Blocks: rise + servo boot + first replies, under 1.2 s when
// healthy. ctrl keeps ticking, so an E-stop or a STOP during the wait still acts.
bool railEnsureUp(Sink out, bool& powered) {
    powered = false;
    if (robot::rail::busUp()) return true;
    // The handover has not finished: the bus below is not ours to write yet.
    if (robot::g_mode_request.load() != robot::Mode::kBench || robot::g_ctrl_owns_bus.load()) {
        out("busy: the control loop owns the bus -- run `bench` first\r\n");
        return false;
    }
    // The pack guard's latch outranks this, as it does a home (homeAll).
    if (robot::battGuard().latched()) {
        out("REFUSED: the pack under-voltage guard is latched; the rail stays off. Swap the "
            "pack, then `batt reset`.\r\n");
        return false;
    }
    // A servo whose rail only just went may not have reset: its torque bit could
    // still be set from before, with an old goal behind it. Any bus write is a motion
    // command, so this one first, and again once it has power.
    if (robot::g_bus) robot::g_bus->torqueEnable(scsbus::kBroadcastId, false);
    // kRailStillUp: right after a drop C1 has not fallen yet. With servos on the rail
    // that takes well under this; on a bare bench it is seconds, so say so.
    const TickType_t t0 = xTaskGetTickCount();
    railguard::Verdict v = robot::rail::requestOn();
    while (v == railguard::Verdict::kRailStillUp &&
           xTaskGetTickCount() - t0 < pdMS_TO_TICKS(300)) {
        vTaskDelay(pdMS_TO_TICKS(20));
        v = robot::rail::requestOn();
    }
    if (v != railguard::Verdict::kOk) {
        say(out, "REFUSED: rail: %s\r\n", railguard::verdictName(v));
        return false;
    }
    const TickType_t limit = pdMS_TO_TICKS(railguard::kRiseTimeoutMs + railguard::kServoBootMs + 200u);
    const TickType_t t1 = xTaskGetTickCount();
    while (!robot::rail::busUp()) {
        const robot::rail::Snapshot r = robot::rail::snapshot();
        if (!r.servo_en || xTaskGetTickCount() - t1 > limit) {
            if (r.servo_en) robot::rail::requestOff(railguard::DropWhy::kRiseTimeout);
            say(out, "REFUSED: rail did not come up: %s (RAIL_V %.1f V)\r\n",
                r.fault != railguard::Fault::kNone ? railguard::faultName(r.fault)
                                                   : railguard::dropName(r.last_drop),
                static_cast<double>(r.rail_mv) / 1000.0);
            return false;
        }
        vTaskDelay(pdMS_TO_TICKS(10));
    }
    powered = true;
    if (robot::g_bus) robot::g_bus->torqueEnable(scsbus::kBroadcastId, false);
    // kServoBootMs is an estimate until the bench measures it: give a slower servo a
    // moment rather than refuse. A silent one is reported by whatever runs next.
    const obs::Calibration& cal = robot::calibration();
    const TickType_t t2 = xTaskGetTickCount();
    for (int b = 0; b < obs::kNumBusJoints; ++b) {
        if (!cal.fitted[b]) continue;
        while (robot::g_bus && !robot::g_bus->ping(obs::kBusServoId[b]) &&
               xTaskGetTickCount() - t2 < pdMS_TO_TICKS(300) && robot::rail::busUp()) {
            vTaskDelay(pdMS_TO_TICKS(5));
        }
    }
    return true;
}

// The command that powered the rail is done with it.
static void railBenchDone() {
    if (!s_rail_typed) robot::rail::requestOff(railguard::DropWhy::kDisarm);
}

// A `home`, the wireless reset, or the fall pick-up's autohome: the bench motions
// that may power the rail, since each is the way back from a fall and ends
// released. A hold's autohome calls homeAll directly: the arm it came from
// powered the rail, and a hold that has lost it has nothing to home.
linkproto::ArmResult homePowered(Sink out, long spd, bool force = false) {
    bool powered = false;
    if (!railEnsureUp(out, powered)) return linkproto::ArmResult::kRailDown;
    const linkproto::ArmResult r = homeAll(out, spd, force);
    if (powered && r != linkproto::ArmResult::kHomePending) railBenchDone();
    return r;
}
#else
static inline linkproto::ArmResult homePowered(Sink out, long spd, bool force = false) {
    return homeAll(out, spd, force);
}
#endif

// -- fall guard, bench half (fallguard.h; ctrl_task runs the armed half) ----
// Tom 2026-11-01, after a turn-in-place step fell over with nothing watching
// (balance only runs inside `pose ... B`): "in the firmware, we should have
// fall detection. Once a fall is detected, motion should stop. After a fall
// when the robot is picked up it should home the servos." And, the same day:
// one system, not a bench one and a policy one -- so this is the SAME module
// ctrl_task uses (components/fallguard), with its one table of limits:
//  - FALL while benched: Motion::kBench, tilt past 30 deg for 100 ms (stands
//    peak at the 12 deg balance abort, so this is a backstop for every phase
//    balance does not cover: shifts, centring, lowering, home). It stops the
//    pose stream, the balance and any home, and turns torque OFF. `pose`/`move`
//    are refused while fallen.
//  - FALL while armed: ctrl's Detector (Motion::kPolicy, 45 deg / 200 ms) goes
//    limp and disarms the loop; the fall arrives here through g_armed_falls and
//    latches THIS Detector, so the recovery below is the same for both.
//  - PICKED UP: within fallguard::kPickupTiltDeg (25) of upright AND
//    |gyro| < kPickupGyroRadS (1.0 rad/s) for kPickupHoldMs (1 s) continuously
//    (a moment upright mid-fall does not count), then `home` runs by itself (2.5 s smooth, play take-up, readback, release)
//    and the latch clears. It never arms. History: the armed loop's auto-CLEAR
//    re-armed torque in the operator's hands (2026-08-30/31) and was removed;
//    this is a slow home that ends released, at Tom's request, and `fall
//    autohome off` restores "wait for a typed `home`". A power-lite image
//    homes the same way: the pick-up powers the rail for it (homePowered),
//    and the home drops it again when it ends (Tom 2026-11-19, #229).
// Every fall, hand-over, pick-up and clear is a flight-recorder Ev::kFall event.
static bool s_fall_on = true;
static bool s_fall_autohome = true;
static fallguard::Detector s_fall;
static uint32_t s_armed_falls_seen = 0;

static void fallEvent(fallguard::Motion m, fallguard::Event e, const char* text) {
    robot::flight::event(flightrec::Ev::kFall, text, static_cast<int32_t>(m), static_cast<int32_t>(e));
}

static bool fallLocked(Sink out) {
    if (!s_fall.fallen()) return false;
    out("refused: FALLEN -- motion locked until the robot is upright and homed (`fall` for status)\r\n");
    return true;
}

// The bench fall guard goes limp: torque off, and on power lite the rail with it.
static void benchFallLimp() {
    if (robot::g_bus) robot::g_bus->torqueEnable(scsbus::kBroadcastId, false);
#if BIMO_POWER_LITE
    robot::rail::requestOff(railguard::DropWhy::kFall);
#endif
}

// An operator cleared the latch (typed `home`, the wireless home, `fall clear`,
// or a fresh arm -- each is someone deciding, looking at the robot).
static void fallClear(const char* why) {
    if (!s_fall.fallen()) return;
    const fallguard::Motion m = s_fall.fellIn();
    s_fall.clear();
    fallEvent(m, fallguard::Event::kCleared, why);
}

// What the armed loop's get-up did (shared.h g_getup_notes).
static void getupTick(Sink out) {
    static uint32_t s_seen = 0;
    const uint32_t n = robot::g_getup_notes.load();
    if (n == s_seen) return;
    s_seen = n;
    const uint8_t what = robot::g_getup_note.load();
    char msg[112];
    if (what == robot::kGetupRefused) {
        snprintf(msg, sizeof msg, "GET-UP refused: not lying on its back or front (or no IMU); disarmed, no torque");
    } else if (what == static_cast<uint8_t>(getup::Event::kNotFollowing)) {
        snprintf(msg, sizeof msg, "GET-UP: %s (%d of %d more than %.0f deg off, or silent); limp",
                 getup::eventName(getup::Event::kNotFollowing), robot::g_getup_joints_off.load(),
                 obs::kNumJoints, static_cast<double>(getup::kGuard.joint_deg));
    } else {
        snprintf(msg, sizeof msg, "GET-UP: %s (%.0f deg from the reference)",
                 getup::eventName(static_cast<getup::Event>(what)),
                 static_cast<double>(robot::g_getup_off_deg.load()));
    }
    fallEvent(fallguard::Motion::kPolicy, fallguard::Event::kNone, msg);
    say(out, "%s\r\n", msg);
}

void fallTickImpl(Sink out) {
    if constexpr (getup::kFitted) getupTick(out);
    // The armed loop's falls first: they arrive while ctrl may still own the
    // bus, so this only LATCHES (ctrl has already released torque) -- the
    // pick-up below runs once the loop is benched.
    const uint32_t af = robot::g_armed_falls.load();
    if (af != s_armed_falls_seen) {
        s_armed_falls_seen = af;
        const float tilt = robot::g_armed_fall_tilt_deg.load();
        char msg[96];
        snprintf(msg, sizeof msg, "armed fall at %.0f deg: loop disarmed, torque off", static_cast<double>(tilt));
        const uint32_t imu_ms = robot::g_armed_fall_imu_ms.load();
        if (imu::lost(true, imu_ms)) {      // no tilt: the IMU went silent, and no attitude may start a home after that
            snprintf(msg, sizeof msg, "IMU LOST while armed: no new reading for %lu ms; disarmed, torque off",
                     static_cast<unsigned long>(imu_ms));
            if (s_fall_on) s_fall.latch(fallguard::Motion::kPolicy, tilt, false);
            fallEvent(fallguard::Motion::kPolicy, fallguard::Event::kFell, msg);
            say(out, "%s\r\n", msg);
            out("  it will NOT home itself: `imu`, `imu reinit`, then `home`\r\n");
        } else if (s_fall_on) {
            s_fall.latch(fallguard::Motion::kPolicy, tilt);
            fallEvent(fallguard::Motion::kPolicy, fallguard::Event::kFell, msg);
            say(out, "FALL (armed loop): torso tilted %.0f deg -- disarmed, torque OFF\r\n", static_cast<double>(tilt));
            say(out, "  pick it up, hold it upright and still: %s\r\n",
                s_fall_autohome ? "it homes itself after 1 s" : "then `home`");
        } else {
            fallEvent(fallguard::Motion::kPolicy, fallguard::Event::kFell, msg);
            say(out, "FALL (armed loop) at %.0f deg -- disarmed, torque OFF; bench fall guard is off, no autohome\r\n",
                static_cast<double>(tilt));
        }
    }
    if (!s_fall_on) return;
    if (robot::g_mode_request.load() != robot::Mode::kBench || robot::g_ctrl_owns_bus.load()) return;
    imu::Sample smp{};
    uint32_t age = 0, steady = 0;
    const bool valid = robot::peekImu(smp, &age, &steady) && smp.valid && age <= kBalStaleMs;   // no decision on no data
    // Silent since the fall, seen or (an armed run starts steady) told by answers that are only just back.
    // Not for a bench fall: a robot that boots lying down falls before its first second is over.
    const bool was_silent = !valid || (s_fall.fellIn() == fallguard::Motion::kPolicy && !imu::steady(valid, age, steady));
    if (was_silent && s_fall.noPickup()) {
        out("the IMU went silent after the fall: it will NOT home itself; `imu`, `imu reinit`, then `home`\r\n");
    }
    const uint32_t now_ms = static_cast<uint32_t>(pdTICKS_TO_MS(xTaskGetTickCount()));
    const fallguard::Event ev = s_fall.update(fallguard::Motion::kBench, valid, smp.up, smp.gyro, now_ms);
    if (ev == fallguard::Event::kFell) {
        s_traj_active = false;
#if BIMO_POWER_LITE
        if (s_home_pending) {   // the beacon must not say HOME_PENDING for ever
            robot::g_arm_result.store(static_cast<uint8_t>(linkproto::ArmResult::kDisarmedFall));
        }
#endif
        s_home_pending = false;
        balStop(out, "FALL"); trimStop(out, "FALL");
        benchFallLimp();
        char msg[64];
        snprintf(msg, sizeof msg, "bench fall at %.0f deg: motion stopped, torque off",
                 static_cast<double>(s_fall.fallTiltDeg()));
        fallEvent(fallguard::Motion::kBench, ev, msg);
        say(out, "FALL: torso tilted %.0f deg -- motion stopped, torque OFF. Pick it up and hold it upright "
            "and still: %s\r\n", static_cast<double>(s_fall.fallTiltDeg()),
            s_fall_autohome ? "it homes itself after 1 s" : "then `home`");
        return;
    }
    if (ev != fallguard::Event::kPickedUp || !s_fall_autohome) return;
    // Power lite: homePowered closes K1 for this home and opens it again when the
    // home ends (homeVerify). Refused -- E-stop, a rail fault, the pack guard -- it
    // says why and the latch stands; the Detector repeats the pick-up, so it retries.
    const fallguard::Motion m = s_fall.fellIn();
    out("FALL cleared: upright and still for 1 s -- homing\r\n");
    if (homePowered(out, kHomeStepsPerSec) != linkproto::ArmResult::kHomePending) {
        out("home did not start -- still FALLEN (`home` to retry)\r\n");
        return;
    }
    s_fall.clear();
    fallEvent(m, fallguard::Event::kPickedUp, "picked up: upright and still 1 s, autohome started");
}

// -- flail guard + operator stop, bench half (shared.h g_armed_holds,
//    g_op_stops; ctrl_task runs the armed half) ------------------------------
// After the first armed policy stand flailed (2026-11-01, flailguard.h):
//  - HOLD handed over from the armed loop -- its flail guard tripped, or a soft
//    operator stop arrived: ctrl froze every servo where it was, torque ON, and
//    benched without releasing. This logs why (flight event kFlail), then waits
//    until the robot is within the flail tilt line (20 deg) and still
//    (|gyro| < flailguard::kHoldGyroRadS, 0.35 rad/s) for 1 s -- standing on its own, or held upright --
//    and runs the bench `home` (2.5 s smooth, play take-up, readback, release).
//    `fall autohome off` (the same switch as the fall pick-up) leaves it held
//    for a typed `home`. Past the bench fall line (30 deg / 100 ms) the bench
//    fall guard takes it from here and goes limp, as for any bench fall. So it
//    does when the IMU goes silent (imu::lostInHold): held blind, it would stay stiff
//    through a fall and on the floor. `fall off` turns both off.
//  - OPERATOR STOP (tools/estop.py) while benched: any bench motion -- pose
//    stream, balance, home -- stops where it is; a HARD stop also releases
//    torque. A reset cut short this way reports DISARMED_STOP: no readback
//    will follow it. Armed, ctrl has already acted; this only logs (kStop),
//    once per burst (the tool repeats its frame for a second).
static uint32_t s_holds_seen = 0, s_stops_seen = 0, s_estops_seen = 0, s_walkrec_seen = 0;
static bool s_hold_cand = false;
static uint32_t s_hold_since = 0;
static TickType_t s_stop_logged = 0;
static bool s_stop_logged_any = false;
constexpr uint32_t kHoldSettleMs = 1000u;

static const char* holdWhy(uint8_t trip) {
    if (trip == robot::kHoldTripOperator) return "operator soft STOP";
    return flailguard::tripName(static_cast<flailguard::Trip>(trip));
}

void cmdTorque(Sink out, int argc, char** argv, bool on);

void flailTickImpl(Sink out) {
    // -- operator stops ---------------------------------------------------
    const uint32_t stops = robot::g_op_stops.load();      // stops, then estops (shared.h)
    const uint32_t estops = robot::g_op_estops.load();
    if (stops != s_stops_seen) {
        const bool hard = estops != s_estops_seen;
        s_stops_seen = stops;
        s_estops_seen = estops;
        const bool benched = robot::g_mode_request.load() == robot::Mode::kBench &&
                             !robot::g_ctrl_owns_bus.load();
        if (benched) {
            s_traj_active = false;
            // A reset cut short gets no readback: say the stop ended it
            // (linkproto::benchStopResult), or HOME_PENDING stands for good.
            const auto was = static_cast<linkproto::ArmResult>(robot::g_arm_result.load());
            const linkproto::ArmResult now_r = linkproto::benchStopResult(was, s_home_pending);
            if (now_r != was) robot::g_arm_result.store(static_cast<uint8_t>(now_r));
            s_home_pending = false;
            balStop(out, "STOP"); trimStop(out, "STOP");
            if (hard) {
                if (robot::g_bus) robot::g_bus->torqueEnable(scsbus::kBroadcastId, false);
                s_hold_pending = false;     // limp: nothing left to home from
            } else {
                // A soft stop leaves a hold holding (it may be this very
                // stop's, handed over by ctrl mid-burst) and restarts its
                // settle: no autohome until 1 s still after the last frame.
                s_hold_cand = false;
            }
        }
        const TickType_t now = xTaskGetTickCount();
        if (!s_stop_logged_any || now - s_stop_logged > pdMS_TO_TICKS(2000)) {
            s_stop_logged_any = true;
            s_stop_logged = now;
            const char* what = hard ? (benched ? "operator HARD STOP (bench): motion stopped, torque OFF"
                                               : "operator HARD STOP (armed): torque OFF, run ended")
                                    : (benched ? "operator soft STOP (bench): motion stopped where it is"
                                               : "operator soft STOP (armed): policy stopped, joints HELD, run ended");
            robot::flight::event(flightrec::Ev::kStop, what, hard ? 1 : 0, benched ? 0 : 1);
            say(out, "%s\r\n", what);
        }
    }

    // -- a trip during a walk, recovered (flailguard.h WalkRecovery) -------
    const uint32_t recs = robot::g_flail_walk_recovers.load();
    if (recs != s_walkrec_seen) {
        s_walkrec_seen = recs;
        const uint8_t trip = robot::g_flail_walk_trip.load();
        const bool deg = trip == static_cast<uint8_t>(flailguard::Trip::kPose) ||
                         trip == static_cast<uint8_t>(flailguard::Trip::kTilt);
        const flailguard::WalkRecovery::Config C{};
        char msg[120];   // say()'s line is 128: keep the whole event on one line
        snprintf(msg, sizeof msg,
                 "FLAIL guard: %s %.2f%s in a walk -> stand over %lu ms, policy runs on, guard off %lu ms",
                 holdWhy(trip), static_cast<double>(robot::g_flail_walk_value.load()), deg ? " deg" : " rad/s",
                 static_cast<unsigned long>(C.ramp_ms), static_cast<unsigned long>(C.grace_ms));
        robot::flight::event(flightrec::Ev::kFlail, msg, trip, 3);
        say(out, "%s\r\n", msg);
    }

    // -- a hold handed over from the armed loop ---------------------------
    const uint32_t holds = robot::g_armed_holds.load();
    if (holds != s_holds_seen) {
        s_holds_seen = holds;
        const uint8_t trip = robot::g_armed_hold_trip.load();
        const float value = robot::g_armed_hold_value.load();
        const int joint = robot::g_armed_hold_joint.load();
        const bool held = robot::g_armed_hold_torque.load();
        char msg[160];
        const bool is_tilt_or_pose = trip == static_cast<uint8_t>(flailguard::Trip::kPose) ||
                                     trip == static_cast<uint8_t>(flailguard::Trip::kTilt);
        if (trip == robot::kHoldTripOperator) {
            snprintf(msg, sizeof msg, "HOLD: operator soft STOP -- policy stopped, joints %s, disarmed",
                     held ? "HELD stiff" : "were already limp");
        } else {
            snprintf(msg, sizeof msg, "FLAIL guard: %s %.2f%s%s%s -- policy stopped, joints %s, disarmed",
                     holdWhy(trip), static_cast<double>(value), is_tilt_or_pose ? " deg" : " rad/s",
                     joint >= 0 && joint < obs::kNumJoints ? " at " : "",
                     joint >= 0 && joint < obs::kNumJoints ? obs::kJointNames[joint] : "",
                     held ? "HELD stiff" : "were already limp");
        }
        robot::flight::event(flightrec::Ev::kFlail, msg, trip, held ? 1 : 0);
        say(out, "%s\r\n", msg);
        s_hold_pending = held && !s_traj_active;    // a home or pose typed since has taken it over already
        // not on the IMU stub (`run stub force`): upright and still is all it ever says
        s_hold_home = s_fall_on && s_fall_autohome && robot::onboardImu() != nullptr;
        s_hold_cand = false;
        if (s_hold_pending) {
            say(out, "  %s\r\n", s_hold_home
                    ? "holding; once it is upright (< 20 deg) and still for 1 s it homes itself (`bench` = limp now)"
                    : "holding (no autohome): `home` to re-zero, `release` or `bench` to go limp");
            static_assert(imu::kReseedMs == 150);    // the text below
            say(out, "  %s\r\n", s_fall_on ? "past 30 deg, or if the IMU goes silent for 150 ms, it goes limp"
                                           : "the bench fall guard is OFF: it holds whatever the IMU says");
        }
    }
    if (!s_hold_pending) return;
    if (robot::g_mode_request.load() != robot::Mode::kBench || robot::g_ctrl_owns_bus.load()) return;
    if (s_fall.fallen()) {            // the bench fall guard went limp: its recovery now
        s_hold_pending = false;
        return;
    }
#if BIMO_POWER_LITE
    if (!robot::rail::busUp()) {  // the rail went: nothing left to home from
        s_hold_pending = false;
        return;
    }
#endif
    imu::Sample smp{};
    uint32_t age = 0, steady = 0;
    const bool have = robot::peekImu(smp, &age, &steady) && smp.valid;
    // Held stiff with no attitude, neither way out of a hold can come: no fall is seen, no upright. So
    // limp, as a silence ends an armed run (docs/firmware-design.md "Silent IMU"); a little later than there.
    if (s_fall_on && s_fall.silentInHold(imu::lostInHold(have, age), fallguard::tiltDeg(smp.up))) {
        s_hold_pending = false;
        benchFallLimp();
        robot::g_arm_result.store(static_cast<uint8_t>(linkproto::ArmResult::kDisarmedFall));   // no longer HELD
        char msg[96];
        snprintf(msg, sizeof msg, "IMU LOST while holding: no new reading for %lu ms; torque off",
                 static_cast<unsigned long>(age));
        fallEvent(fallguard::Motion::kBench, fallguard::Event::kFell, msg);
        say(out, "%s\r\n", msg);
        out("  LIMP, and it will NOT home itself: `imu`, `imu reinit`, then `home`\r\n");
        return;
    }
    if (!s_hold_home) return;
    const bool valid = imu::steady(have, age, steady);
    const uint32_t now_ms = static_cast<uint32_t>(pdTICKS_TO_MS(xTaskGetTickCount()));
    const float w = sqrtf(smp.gyro[0] * smp.gyro[0] + smp.gyro[1] * smp.gyro[1] + smp.gyro[2] * smp.gyro[2]);
    if (!(valid && fallguard::tiltDeg(smp.up) < flailguard::kLimits.tilt_deg && w < flailguard::kHoldGyroRadS)) {
        s_hold_cand = false;
        return;
    }
    if (!s_hold_cand) {
        s_hold_cand = true;
        s_hold_since = now_ms;
    }
    if (static_cast<uint32_t>(now_ms - s_hold_since) < kHoldSettleMs) return;
    // The pack guard watches the bench too (issue #109) and refuses a home once it
    // has latched, so this hold would never end. Upright and still, it ends the way a
    // home would have, released, without the move (and, on power lite, the rail goes).
    if (robot::battGuard().latched()) {
        out("HOLD: upright and still for 1 s, but the pack guard has latched -- releasing, "
            "no home on a flat pack\r\n");
        char rel[] = "release";
        char* av[] = {rel};
        cmdTorque(out, 1, av, false);
        s_hold_pending = false;           // once, whatever the bus said
        robot::flight::event(flightrec::Ev::kFlail, "hold: pack guard latched, released", 0, 4);
        return;
    }
    out("HOLD: upright and still for 1 s -- homing\r\n");
    if (homeAll(out, kHomeStepsPerSec) != linkproto::ArmResult::kHomePending) {
        out("home did not start -- still HOLDING (`home` to retry, `release` to go limp)\r\n");
        s_hold_pending = true;
        s_hold_cand = false;
        return;
    }
    robot::flight::event(flightrec::Ev::kFlail, "hold: upright and still 1 s, autohome started", 0, 2);
}

// `flail` status | on | off | stopgrace <ms>
void cmdFlail(Sink out, int argc, char** argv) {
    if (argc >= 2 && tetherOnly(out, "`flail on|off|stopgrace` switches a safety guard")) return;
    if (argc >= 2 && !strcmp(argv[1], "stopgrace")) {
        const char* arg = argc == 3 ? argv[2] : "";
        char* end = nullptr;
        const long ms = strtol(arg, &end, 10);
        if (end == arg || *end != '\0' || ms < 0 || ms > static_cast<long>(flailguard::kPoseGraceMaxMs)) {
            say(out, "flail: stopgrace <ms>, 0 (off) .. %lu\r\n",
                static_cast<unsigned long>(flailguard::kPoseGraceMaxMs));
            return;
        }
        robot::g_flail_stop_grace_ms.store(static_cast<uint32_t>(ms));
    }
    if (argc >= 2 && !strcmp(argv[1], "on")) robot::g_flail_on.store(true);
    else if (argc >= 2 && !strcmp(argv[1], "off")) robot::g_flail_on.store(false);
    const flailguard::Limits& L = flailguard::kLimits;
    const flailguard::WalkRecovery::Config WC{};
    say(out, "flail guard (flailguard.h) %s: a trip at the stand -> policy stopped, joints HELD, disarmed\r\n",
        robot::g_flail_on.load() ? "ON" : "OFF (the armed loop is NOT judged)");
    say(out, "  a trip within %lu ms of a walk/step command -> command to the stand over %lu ms,\r\n",
        static_cast<unsigned long>(WC.recent_ms), static_cast<unsigned long>(WC.ramp_ms));
    say(out, "    the policy keeps balancing, the guard pauses %lu ms; once per run (WalkRecovery)\r\n",
        static_cast<unsigned long>(WC.grace_ms));
    say(out, "  pose    written target > %.0f deg from the stand for %lu ms (stand command, after the ramp)\r\n",
        static_cast<double>(flailguard::poseLimitDeg(nullptr)), static_cast<unsigned long>(L.pose_hold_ms));
    const uint32_t sg = robot::g_flail_stop_grace_ms.load();
    if (sg == 0) {
        out("          stopgrace 0 (off): judged from the first stand tick after a walk\r\n");
    } else {
        say(out, "          stopgrace %lu ms: after a walk, not while `standclock coast` finishes the step\r\n",
            static_cast<unsigned long>(sg));
    }
    say(out, "  rate    |gyro| EMA(%.1f s) > %.2f rad/s (walking: > %.2f)\r\n",
        static_cast<double>(L.rate_tau_s), static_cast<double>(L.rate_rad_s),
        static_cast<double>(L.rate_walk_rad_s));
    say(out, "  tilt    > %.0f deg for %lu ms (the fall guard, limp, stays at 45)\r\n",
        static_cast<double>(L.tilt_deg), static_cast<unsigned long>(L.tilt_hold_ms));
    say(out, "  chatter mean |d raw target/dt| EMA(%.1f s) > %.1f rad/s\r\n", static_cast<double>(L.chatter_tau_s),
        static_cast<double>(L.chatter_rad_s));
    say(out, "  %lu walk recover(ies) since boot\r\n",
        static_cast<unsigned long>(robot::g_flail_walk_recovers.load()));
    say(out, "  %lu hold(s) since boot%s%s; %s\r\n", static_cast<unsigned long>(robot::g_armed_holds.load()),
        robot::g_armed_holds.load() ? ", last: " : "",
        robot::g_armed_holds.load() ? holdWhy(robot::g_armed_hold_trip.load()) : "",
        !s_hold_pending ? "not holding" : s_hold_home ? "HOLDING now, homes when upright and still"
                                                      : "HOLDING now, no autohome");
}

// `heading` status | on | off | k <gain>: the IMU heading loop around the walking policy
// (flailguard/heading_hold.h). On at boot.
void cmdHeading(Sink out, int argc, char** argv) {
    // Like shape / limit: a setting for the next run, allowed over Wi-Fi while benched
    // (wcli/policy.cpp kBenchAny); armed, the Wi-Fi allowlist refuses it.
    if (argc >= 2 && !strcmp(argv[1], "on")) robot::g_heading_on.store(true);
    else if (argc >= 2 && !strcmp(argv[1], "off")) robot::g_heading_on.store(false);
    else if (argc >= 3 && !strcmp(argv[1], "k")) {
        const float k = strtof(argv[2], nullptr);
        if (k >= 0.0f && k <= 3.0f) robot::g_heading_k.store(k);
        else out("heading: k must be 0..3 (rad/s per rad)\r\n");
    }
    const flailguard::HeadingHold::Config C{};
    say(out, "heading hold %s: k %.2f rad/s per rad, |wz| <= %.2f rad/s, while walking\r\n",
        robot::g_heading_on.load() ? "ON" : "OFF", static_cast<double>(robot::g_heading_k.load()),
        static_cast<double>(C.wz_max));
    say(out, "  last error %+.1f deg, correction %+.2f rad/s\r\n",
        static_cast<double>(robot::g_heading_err.load() * 57.2958f),
        static_cast<double>(robot::g_heading_corr.load()));
}

// `fall` status | on | off | autohome on|off | clear
void cmdFall(Sink out, int argc, char** argv) {
    if (argc >= 2 && tetherOnly(out, "`fall on|off|autohome|clear` switches a safety guard")) return;
    if (argc >= 2 && !strcmp(argv[1], "on")) s_fall_on = true;
    else if (argc >= 2 && !strcmp(argv[1], "off")) s_fall_on = false;
    else if (argc >= 3 && !strcmp(argv[1], "autohome")) s_fall_autohome = !strcmp(argv[2], "on");
    else if (argc >= 2 && !strcmp(argv[1], "clear")) fallClear("fall clear");
    const fallguard::Limits pl = fallguard::kPolicyLimits, bl = fallguard::kBenchLimits;
    say(out, "fall guard (fallguard.h): armed policy tilt > %.0f deg for %lu ms; bench > %.0f deg for %lu ms\r\n",
        static_cast<double>(acosf(pl.fall_up_z) * 57.29578f), static_cast<unsigned long>(pl.debounce_ms),
        static_cast<double>(acosf(bl.fall_up_z) * 57.29578f), static_cast<unsigned long>(bl.debounce_ms));
    say(out, "  bench guard %s, autohome %s (upright < %.0f deg, |gyro| < %.2f rad/s for %lu ms)\r\n",
        s_fall_on ? "ON" : "OFF", s_fall_autohome ? "ON" : "OFF", static_cast<double>(fallguard::kPickupTiltDeg),
        static_cast<double>(fallguard::kPickupGyroRadS), static_cast<unsigned long>(fallguard::kPickupHoldMs));
    say(out, "  %s, %lu fall(s) since boot (bench + armed), last %.0f deg\r\n",
        s_fall.fallen() ? (s_fall.fellIn() == fallguard::Motion::kPolicy ? "FALLEN in the armed loop (motion locked)"
                                                                         : "FALLEN on the bench (motion locked)")
                        : "not fallen",
        static_cast<unsigned long>(s_fall.falls()), static_cast<double>(s_fall.fallTiltDeg()));
}

// The tethered `home`. 0 steps/s asks for the servo's maximum, same
// convention as `move` and `pose`. It also clears a fall latch (a deliberate
// `home` after a fall is the manual form of autohome). `home force [steps/s]`
// skips the plausibility check on the joints' start (homeAll).
void cmdHome(Sink out, int argc, char** argv) {
    const bool force = argc >= 2 && !strcmp(argv[1], "force");
    if (force && tetherOnly(out, "`home force` skips the calibration check")) return;
    const int at = force ? 2 : 1;
    const long spd = argc > at ? num(argv[at], kHomeStepsPerSec) : kHomeStepsPerSec;
#if BIMO_POWER_LITE
    // A home the rail refused has not recovered anything: the latch stands.
    if (homePowered(out, spd, force) == linkproto::ArmResult::kHomePending) {
        fallClear("typed home");
    }
#else
    fallClear("typed home");
    homePowered(out, spd, force);
#endif
}

void cmdObsFreeze(Sink out, int argc, char** argv) {
    // obsfreeze [none|up|gyro|imu|dq ...] -- bench diagnostic, not persistent.
    if (argc >= 2) {
        uint32_t fz = 0;
        for (int i = 1; i < argc; ++i) {
            if (!strcmp(argv[i], "none")) fz = 0;
            else if (!strcmp(argv[i], "up")) fz |= robot::kObsFreezeUp;
            else if (!strcmp(argv[i], "gyro")) fz |= robot::kObsFreezeGyro;
            else if (!strcmp(argv[i], "imu")) fz |= robot::kObsFreezeUp | robot::kObsFreezeGyro;
            else if (!strcmp(argv[i], "dq")) fz |= robot::kObsFreezeDq;
            else if (!strncmp(argv[i], "gain=", 5)) {
                const float g = strtof(argv[i] + 5, nullptr);
                if (!(g >= 0.0f && g <= 2.0f)) { out("obsfreeze: gain= must be 0..2\r\n"); return; }
                robot::g_obs_gyro_gain.store(g);
                continue;
            }
            else { say(out, "obsfreeze: unknown '%s' (none|up|gyro|imu|dq)\r\n", argv[i]); return; }
        }
        robot::g_obs_freeze.store(fz);
    }
    const uint32_t fz = robot::g_obs_freeze.load();
    say(out, "obsfreeze: up %s  gyro %s x%.2f  dq %s  (policy obs only; beacon + guards see real values)\r\n",
        (fz & robot::kObsFreezeUp) ? "FROZEN(0,0,1)" : "live",
        (fz & robot::kObsFreezeGyro) ? "FROZEN(0)" : "live",
        static_cast<double>(robot::g_obs_gyro_gain.load()),
        (fz & robot::kObsFreezeDq) ? "FROZEN(0)" : "live");
}

void cmdShape(Sink out, int argc, char** argv) {
    // Live-tunable on purpose: a single atomic float with one writer (here)
    // and one reader (ctrl), per the shared.h rules -- so the pole can be
    // swept while the robot walks and the jerk change felt directly.
    if (argc >= 2) {
        const float hz = strtof(argv[1], nullptr);
        if (hz < 0.0f || hz > 25.0f) {
            out("hz must be 0 (off) .. 25 (Nyquist at the 50 Hz tick)\r\n");
            return;
        }
        robot::g_shape_hz.store(hz);
    }
    const float hz = robot::g_shape_hz.load();
    if (hz > 0.0f) {
        say(out, "shape: C2 pole %.2f Hz (3 cascaded lags) + per-joint goal "
            "speed\r\n", static_cast<double>(hz));
    } else {
        out("shape: off (raw targets, max-speed slew)\r\n");
    }
}

void cmdLimit(Sink out, int argc, char** argv) {
    // limit [off | on | <vmax deg/s> [<amax deg/s^2> [<jmax deg/s^3>]]]
    // obs::MotionLimiter, live like `shape`: three atomics, one writer
    // (here), one reader (ctrl), vmax written last (shared.h g_limit_*).
    // `on` = the proposed obs::kLimit* settings; an omitted amax / jmax keeps
    // the current one; jmax 0 = no jerk limit.
    if (argc >= 2) {
        if (!strcmp(argv[1], "off")) {
            robot::g_limit_vmax.store(0.0f);
        } else {
            float v = obs::kLimitVmaxDeg, a = obs::kLimitAmaxDeg, j = obs::kLimitJmaxDeg;
            if (strcmp(argv[1], "on") != 0) {
                char* end = nullptr;
                v = strtof(argv[1], &end);
                if (end == argv[1]) {
                    out("limit [off|on|<vmax deg/s> [<amax deg/s^2> [<jmax deg/s^3>]]]\r\n");
                    return;
                }
                a = argc >= 3 ? strtof(argv[2], nullptr) : robot::g_limit_amax.load();
                j = argc >= 4 ? strtof(argv[3], nullptr) : robot::g_limit_jmax.load();
            }
            // vmax: the servo's goal-speed register tops out at 3400 steps/s
            // (299 deg/s); amax: 100 deg/s^2 is a 2 s stop from 200 deg/s
            if (!(v >= 1.0f && v <= 300.0f)) { out("limit: vmax 1..300 deg/s\r\n"); return; }
            if (!(a >= 100.0f && a <= 100000.0f)) {
                out("limit: amax 100..100000 deg/s^2\r\n");
                return;
            }
            if (!(j == 0.0f || (j >= 1000.0f && j <= 1.0e7f))) {
                out("limit: jmax 0 (off) or 1000..1e7 deg/s^3\r\n");
                return;
            }
            robot::g_limit_amax.store(a);
            robot::g_limit_jmax.store(j);
            robot::g_limit_vmax.store(v);     // last: the enable
        }
    }
    const float v = robot::g_limit_vmax.load();
    const float a = robot::g_limit_amax.load();
    const float j = robot::g_limit_jmax.load();
    if (v > 0.0f && a > 0.0f) {
        const int n = obs::limitTaps(a, j, obs::kControlDt);
        say(out, "limit: vmax %.0f deg/s  amax %.0f deg/s^2 (stop from vmax: %.0f ms, %.1f deg)\r\n",
            static_cast<double>(v), static_cast<double>(a),
            static_cast<double>(1000.0f * v / a), static_cast<double>(0.5f * v * v / a));
        if (n > 1) {
            say(out, "       jerk <= %.0f deg/s^3 (S-curve boxcar %d ticks, +%.0f ms delay)\r\n",
                static_cast<double>(2.0f * a / (static_cast<float>(n) * obs::kControlDt)), n,
                static_cast<double>(500.0f * static_cast<float>(n - 1) * obs::kControlDt));
        } else {
            out("       jerk: unlimited (no S-curve)\r\n");
        }
        out("       goal speed = the limited velocity x1.25\r\n");
    } else {
        out("limit: off (shaped targets go to the servos unbounded)\r\n");
    }
}

void cmdStandClock(Sink out, int argc, char** argv) {
    // standclock [run|freeze|coast [<phase rad>]] -- what the gait clock does
    // at a plain stand (obs::StandClock; experiments/policy/stand-still).
    // Live, one writer (here), one reader (ctrl); not persistent: boot = run.
    if (argc >= 2) {
        obs::StandClock m;
        if (!strcmp(argv[1], "run") || !strcmp(argv[1], "off")) m = obs::StandClock::kRun;
        else if (!strcmp(argv[1], "freeze")) m = obs::StandClock::kFreeze;
        else if (!strcmp(argv[1], "coast")) m = obs::StandClock::kCoast;
        else { out("standclock: run|freeze|coast [phase rad, -3.1416..3.1416]\r\n"); return; }
        if (argc >= 3) {
            const float ph = strtof(argv[2], nullptr);
            if (!(ph >= -3.1416f && ph <= 3.1416f)) {
                out("standclock: phase must be -3.1416..3.1416 rad\r\n");
                return;
            }
            robot::g_stand_phase.store(ph);
        }
        robot::g_stand_clock.store(static_cast<uint8_t>(m));
    }
    const auto m = static_cast<obs::StandClock>(robot::g_stand_clock.load());
    if (obs::kClockStandFreeze) {
        out("standclock: this policy was trained with the clock HELD at a stand -- "
            "it always holds (option ignored)\r\n");
    }
    if (m == obs::StandClock::kCoast) {
        say(out, "standclock: coast -- at a plain stand the clock keeps %.2f Hz until phase "
            "%.3f rad, then holds\r\n", static_cast<double>(obs::kGaitFreqHz),
            static_cast<double>(robot::g_stand_phase.load()));
    } else if (m == obs::StandClock::kFreeze) {
        out("standclock: freeze -- at a plain stand the clock holds where it is\r\n");
    } else {
        out(walkref::kFitted
                ? "standclock: run -- the clock runs at a stand (this policy was trained with coast)\r\n"
                : "standclock: run -- the clock runs at a stand, as trained (default)\r\n");
    }
}

// `walkref` status | time | zero on|off: the walking reference the policy corrects (walkref/player.h).
// Only in a build that has one, and not on the Wi-Fi allowlist (wcli/policy.cpp): USB.
void cmdWalkref(Sink out, int argc, char** argv) {
    constexpr double kDegPerRad = 57.29578;
    robot::WalkRefStatus& w = robot::g_walkref;
    if (argc >= 3 && !strcmp(argv[1], "zero")) {
        if (robot::g_ctrl_owns_bus.load()) {
            out("walkref zero: bench first (it changes every goal at once)\r\n");
            return;
        }
        w.zero_action.store(!strcmp(argv[2], "on"));
    } else if (argc >= 2 && !strcmp(argv[1], "time")) {
        // What a tick costs, off the loop: 200 ticks of a walk on a scratch state, nothing written.
        walkref::State s;
        walkref::Input in;
        walkref::Output o;
        in.cmd[0] = 0.12f;
        uint32_t sum = 0, worst = 0;
        for (int i = 0; i < 200; ++i) {
            in.phase = 0.0942478f * static_cast<float>(i % 67) - 3.14159f;
            const int64_t t0 = esp_timer_get_time();
            walkref::tick(s, in, o);
            const uint32_t us = static_cast<uint32_t>(esp_timer_get_time() - t0);
            sum += us;
            if (us > worst) worst = us;
        }
        say(out, "walkref time: %lu us mean, %lu us worst of 200 ticks (budget 20000)\r\n",
            static_cast<unsigned long>(sum / 200), static_cast<unsigned long>(worst));
    }
    const uint16_t f = w.flags.load();
    const uint8_t used = w.inputs.load();
    say(out, "walkref: %s; last tick %lu us%s%s%s%s%s\r\n",
        w.zero_action.load() ? "reference ALONE (the policy's correction is off)" : "reference + policy",
        static_cast<unsigned long>(w.us.load()), (used & robot::kWalkRefHolding) ? ", start hold" : "",
        (f & walkref::kFlagStanding) ? ", standing" : "", (f & walkref::kFlagStepping) ? ", stepping" : "",
        (f & walkref::kFlagReacting) ? ", WALL REACTION" : "",
        (f & walkref::kFlagCalActive) ? ", stand calibration" : "");
    say(out, "  rock: measured %+.2f, estimate %+.2f deg (legs %s)\r\n",
        static_cast<double>(w.rock.load()) * kDegPerRad, static_cast<double>(w.rock_hat.load()) * kDegPerRad,
        (used & robot::kWalkRefLegs) ? "read" : "NOT used");
    say(out, "  shoulders off their baseline: L %+.4f, R %+.4f rad (a wall: %.4f; %s)\r\n",
        static_cast<double>(w.shoulder[0].load()), static_cast<double>(w.shoulder[1].load()),
        static_cast<double>(walkref::gen::kAdThr),
        (used & robot::kWalkRefShoulders) ? "read" : "NOT used");
    float q[walkref::kNumLeg];
    walkref::standPose(q);
    out("  stand pose, deg:");
    for (int i = 0; i < walkref::kNumLeg; ++i) {
        say(out, " %s %.1f", obs::kJointNames[i], static_cast<double>(q[i]) * kDegPerRad);
    }
    out("\r\n");
}

void cmdTorque(Sink out, int argc, char** argv, bool on) {
    scsbus::Bus* bus = claimBus(out);
    if (!bus) return;
    const bool one = argc >= 2;
    const uint8_t id = one ? static_cast<uint8_t>(num(argv[1]))
                           : scsbus::kBroadcastId;
    balStop(out, on ? "torque" : "release"); trimStop(out, on ? "torque" : "release");
    const scsbus::Status st = bus->torqueEnable(id, on);
    say(out, "%s %s: %s\r\n", on ? "torque" : "release",
        one ? argv[1] : "all", statusName(st));
    // Only a release of every servo ends a hold.
    if (!on && id == scsbus::kBroadcastId && st == scsbus::Status::kOk) s_hold_pending = false;
    else holdNoHome(out);
#if BIMO_POWER_LITE
    // Released, so a rail the firmware powered (an arm, whose hold this ends) has no
    // reason left. A home still under way ends its own way (homeVerify).
    if (!on && !one && !s_home_pending) railBenchDone();
#endif
}

void cmdMiddle(Sink out, int argc, char** argv) {
    if (tetherOnly(out, "`middle` writes servo EEPROM")) return;
    scsbus::Bus* bus = claimBus(out);
    if (!bus) return;
    if (argc < 2) { out("usage: middle <id>\r\n"); return; }
    const long id = num(argv[1]);
    const scsbus::Status st = bus->setMiddle(static_cast<uint8_t>(id));
    say(out, "id %ld: current position latched as 2048 (%s). Torque is now "
             "OFF -- re-`torque` before loading the joint.\r\n",
        id, statusName(st));
    holdNoHome(out);
}

void cmdVolt(Sink out) {
    // The INA219 first: it needs neither the bus nor the rail (main/pack_sense.h).
    const robot::PackSenseStatus ps = robot::packSenseStatus();
    if (ps.mv != 0) {
        say(out, "pack %.2f V (INA219, 4 mV)%s\r\n", ps.mv / 1000.0,
            ps.mv <= battguard::kWarn3S * 100u ? "  *** LAND THE ROBOT (3S floor) ***" : "");
    } else {
        say(out, "pack: no INA219 reading (%s)\r\n",
            ps.missing ? "the chip does not answer at 0x42" : "none yet");
    }
    scsbus::Bus* bus = claimBus(out);
    if (!bus) return;
    // Each servo's own register 62, at 0.1 V: the pack at the servo end, under load.
    int n = 0;
    int sum = 0;
    const obs::Calibration& cal = robot::calibration();
    for (int b = 0; b < obs::kNumBusJoints; ++b) {
        if (!cal.fitted[b]) continue;
        uint8_t dv = 0;
        if (bus->readVoltageDeciVolts(obs::kBusServoId[b], dv) ==
            scsbus::Status::kOk) {
            sum += dv;
            ++n;
        }
    }
    if (!n) { out("no servo answered\r\n"); return; }
    const double v = sum / 10.0 / n;
    say(out, "bus %.1f V (mean of %d servos, 0.1 V resolution)%s\r\n", v, n,
        v * 10.0 <= battguard::kWarn3S
            ? "  *** LAND THE ROBOT (3S floor) ***" : "");
}

// The pack guard. Read-only unless `batt reset` or `batt pack on|off`. ctrl
// owns the guard and feeds it in both modes, so a reset is a request it applies
// on its next tick (shared.h g_batt_reset_req), benched only.
void cmdBatt(Sink out, int argc, char** argv) {
    const battguard::Guard& g = robot::battGuard();
    if (argc >= 2 && !strcmp(argv[1], "reset")) {
        if (tetherOnly(out, "`batt reset` clears the pack-guard latch")) return;
        if (robot::g_mode_request.load() != robot::Mode::kBench ||
            robot::g_ctrl_owns_bus.load()) {
            out("busy: the control loop is armed -- `bench` first\r\n");
            return;
        }
        robot::g_batt_reset_req.fetch_add(1);
        vTaskDelay(pdMS_TO_TICKS(60));            // ctrl applies it within a tick
        // Report what the guard says now, not what was asked: ctrl drops a request
        // that finds the loop armed, and a pack still at the line re-trips it.
        if (g.latched()) {
            out("pack guard NOT cleared: still latched (armed meanwhile, or the pack is "
                "still at the line) -- see `batt`\r\n");
        } else {
            out("pack guard cleared -- do this ONLY after swapping in a fresh pack; "
                "a pack still at the line trips it again within a second\r\n");
        }
        return;
    }
    // `batt pack off`: the guard stops taking the INA219 (servos only, as before
    // issue #109), for a chip that misreads. RAM only: on again at the next boot.
    if (argc >= 3 && !strcmp(argv[1], "pack")) {
        if (tetherOnly(out, "`batt pack` changes what the pack guard reads")) return;
        const bool on = !strcmp(argv[2], "on");
        if (!on && strcmp(argv[2], "off") != 0) {
            out("usage: batt pack on|off\r\n");
            return;
        }
        robot::g_pack_guard_on.store(on);
        say(out, "pack guard: %s\r\n",
            on ? "INA219 and servos, the lower of the two"
               : "servos only; the INA219 is reported, not guarded on (until reboot)");
        return;
    }
    const char* lvl = "?";
    switch (g.level()) {
        case battguard::Level::kOk: lvl = "ok"; break;
        case battguard::Level::kWarn: lvl = "WARN (land it)"; break;
        case battguard::Level::kLanding: lvl = "LANDING (crouching)"; break;
        case battguard::Level::kSafe: lvl = "SAFE (torque off, latched)"; break;
    }
    say(out, "pack %s -- last %.1f V, warn %.1f V, land %.1f V\r\n", lvl,
        g.lastDv() / 10.0, g.warnDv() / 10.0, g.landDv() / 10.0);
    {
        const robot::PackSenseStatus ps = robot::packSenseStatus();
        if (ps.mv != 0) {
            say(out, "  INA219 %.2f V", ps.mv / 1000.0);
        } else {
            say(out, "  INA219 no reading (%s)", ps.missing ? "not answering" : "none yet");
        }
        say(out, ", %s; %lu reads, %lu failures, config 0x%04X%s\r\n",
            !robot::g_pack_guard_on.load() ? "NOT guarded on (`batt pack off`)"
            : robot::g_pack_guarding.load() ? "guarded on (the lower of it and the servos)"
                                            : "guard on the servos alone",
            static_cast<unsigned long>(ps.reads), static_cast<unsigned long>(ps.failures),
            ps.config, ps.config_reset ? " (was reset: not converting)" : "");
    }
    say(out, "  %d/%d consecutive ticks below the land line, crouch cmd "
             "%.2f\r\n",
        g.belowTicks(), battguard::kConfirmTicks,
        static_cast<double>(g.crouch()));
    if (g.latched()) {
        out("  LATCHED. Swap the pack, then `batt reset` (bench mode) or "
            "reboot.\r\n");
    }
    if (g.lastDv() == 0) {
        out("  (no reading yet: the INA219 has not answered, and no armed tick has "
            "read the servos)\r\n");
    }
}

// -- position-loop gains (Plan B) -------------------------------------------
//
// Registers 21 (P) and 22 (D) live in each servo's EEPROM. Plan B raises P on
// the rolls and knees, and a factory reset or a swapped spare silently comes
// back at 32 -- so the robot reads them back at boot and before every arm and
// refuses on any difference from main/servo_gains.h (docs/servo-map.md
// section 4). `gains <id> <p> <d>` is the one register write the CLI offers
// beyond `id` and `middle`, and it is gated like them: bench mode, one servo
// by ID, and only with that servo's torque OFF (scsbus::writePositionGains).

void eepromSettle() { vTaskDelay(pdMS_TO_TICKS(kEepromCommitMs)); }

// -- STS3215 RAM response config (2026-11-02) ------------------------------
// The STS3215's factory RAM regs 85 = 50 and 81 = 20 add ~50-60 ms of start delay and halve the
// slew: measured with `stepresp` on the robot, 85 -> 0 cut the dead time 63-78 -> 18-24 ms and
// 81 -> 1 halved the rise (t90 ~200 -> ~95 ms); the STS3250 hip rolls ship with 0 / 1. That dead
// time is what made the first policy stand flail (2026-11-01 RCA). RAM, so it is lost whenever the
// SERVO pack power-cycles: applied and verified with the gains before every arm and at boot, and
// re-applied by servoRamTick when a benched check finds it reset. `servocfg factory` restores the
// factory values for comparison (and stops the re-apply) until `servocfg fast`.
constexpr uint8_t kRegStartDelay = 85, kRegRise = 81, kRegModelH = 4, kModelHSts3215 = 3;
constexpr uint8_t kFastStartDelay = 0, kFastRise = 1, kFactoryStartDelay = 50, kFactoryRise = 20;
static bool s_servo_fast = true;
static uint32_t s_servo_reapplied = 0;

// Write (if `write`) and verify regs 85/81 on every fitted STS3215. True when all read back as
// wanted. Silent unless something fails or `verbose`.
static bool applyServoRam(scsbus::Bus* bus, Sink out, bool write, bool verbose) {
    const uint8_t want85 = s_servo_fast ? kFastStartDelay : kFactoryStartDelay;
    const uint8_t want81 = s_servo_fast ? kFastRise : kFactoryRise;
    const obs::Calibration& cal = robot::calibration();
    int n = 0, bad = 0;
    for (int b = 0; b < obs::kNumBusJoints; ++b) {
        if (!cal.fitted[b]) continue;
        const uint8_t id = obs::kBusServoId[b];
        uint8_t model = 0;
        if (bus->readU8(id, kRegModelH, model) != scsbus::Status::kOk) {
            say(out, "  servocfg %-12s id %2u: NO REPLY\r\n", obs::kBusJointNames[b], static_cast<unsigned>(id));
            ++bad;
            continue;
        }
        if (model != kModelHSts3215) continue;
        ++n;
        if (write) {
            bus->writeU8(id, kRegStartDelay, want85);
            bus->writeU8(id, kRegRise, want81);
        }
        uint8_t r85 = 0xFF, r81 = 0xFF;
        bus->readU8(id, kRegStartDelay, r85);
        bus->readU8(id, kRegRise, r81);
        const bool ok = (r85 == want85 && r81 == want81);
        if (!ok) ++bad;
        if (verbose || !ok)
            say(out, "  servocfg %-12s id %2u  reg85 %3u reg81 %3u  %s\r\n", obs::kBusJointNames[b],
                static_cast<unsigned>(id), static_cast<unsigned>(r85), static_cast<unsigned>(r81),
                ok ? "ok" : "MISMATCH");
    }
    if (verbose || bad)
        say(out, "servocfg: %s (STS3215 reg85 %u reg81 %u) on %d servo(s), %d bad\r\n",
            s_servo_fast ? "FAST" : "FACTORY", static_cast<unsigned>(want85), static_cast<unsigned>(want81), n, bad);
    return bad == 0;
}

// Read 21/22 from every servo the loop drives and compare with the expected
// table. Prints every row when `verbose`, else only the ones that fail.
// True when every servo answered with exactly its expected P/D.
bool checkGains(scsbus::Bus* bus, Sink out, bool verbose) {
    // STS3215 response config first (RAM: write + verify every time -- the servo pack may have
    // power-cycled since boot). A failure refuses the arm exactly like a gain mismatch.
    const bool ram_ok = applyServoRam(bus, out, true, verbose);
    // Every FITTED bus joint: a servo the robot does not carry has nothing
    // to verify, and one it does carry is checked whether or not the policy
    // drives it (the loop holds the others).
    scsbus::GainExpect want[obs::kNumBusJoints];
    const char* names[obs::kNumBusJoints];
    size_t n = 0;
    const obs::Calibration& cal = robot::calibration();
    for (int b = 0; b < obs::kNumBusJoints; ++b) {
        if (!cal.fitted[b]) continue;
        // servo_gains.h static_asserts that every bus servo has a row.
        const scsbus::GainExpect* e = robot::expectedGainsFor(obs::kBusServoId[b]);
        if (!e) continue;
        want[n] = *e;
        names[n] = obs::kBusJointNames[b];
        ++n;
    }
    scsbus::GainCheck got[obs::kNumBusJoints];
    const size_t bad = scsbus::checkPositionGains(*bus, want, n, got);
    for (size_t i = 0; i < n; ++i) {
        if (!verbose && got[i].ok) continue;
        if (!got[i].answered) {
            say(out, "  %-12s id %2u  expect P %3u D %3u  read: NO REPLY\r\n",
                names[i], static_cast<unsigned>(got[i].id),
                static_cast<unsigned>(want[i].gains.p),
                static_cast<unsigned>(want[i].gains.d));
            continue;
        }
        say(out, "  %-12s id %2u  expect P %3u D %3u  read P %3u D %3u  %s\r\n",
            names[i], static_cast<unsigned>(got[i].id),
            static_cast<unsigned>(want[i].gains.p),
            static_cast<unsigned>(want[i].gains.d),
            static_cast<unsigned>(got[i].read.p),
            static_cast<unsigned>(got[i].read.d),
            got[i].ok ? "ok" : "MISMATCH");
    }
    if (bad) {
        say(out, "gains: %u of %u servo(s) NOT at their expected P/D -- arming "
            "is refused (docs/servo-map.md section 4)\r\n",
            static_cast<unsigned>(bad), static_cast<unsigned>(n));
    } else if (verbose) {
        say(out, "gains: all %u servos at their expected P/D\r\n",
            static_cast<unsigned>(n));
    }
    return bad == 0 && ram_ok;
}

// Benched housekeeping: every 5 s, if the pose streamer is idle, read reg 85 of the first fitted
// STS3215; if it no longer holds the wanted value (servo power-cycled), re-apply to all.
static TickType_t s_servo_ram_next = 0;
void servoRamTickImpl(Sink out) {
    const TickType_t now = xTaskGetTickCount();
    if (now < s_servo_ram_next) return;
    s_servo_ram_next = now + pdMS_TO_TICKS(5000);
    if (robot::g_mode_request.load() != robot::Mode::kBench || robot::g_ctrl_owns_bus.load() ||
        !robot::g_bus || s_traj_active)
        return;
#if BIMO_POWER_LITE
    if (!robot::rail::busUp()) return;
#endif
    scsbus::Bus* bus = robot::g_bus;
    const obs::Calibration& cal = robot::calibration();
    const uint8_t want85 = s_servo_fast ? kFastStartDelay : kFactoryStartDelay;
    for (int b = 0; b < obs::kNumBusJoints; ++b) {
        if (!cal.fitted[b]) continue;
        uint8_t model = 0, r85 = 0;
        const uint8_t id = obs::kBusServoId[b];
        if (bus->readU8(id, kRegModelH, model) != scsbus::Status::kOk || model != kModelHSts3215) continue;
        if (bus->readU8(id, kRegStartDelay, r85) != scsbus::Status::kOk) return;   // pack off: next time
        if (r85 != want85) {
            ++s_servo_reapplied;
            say(out, "servocfg: STS3215 reg85 reads %u (servos power-cycled?) -- re-applying %s config\r\n",
                static_cast<unsigned>(r85), s_servo_fast ? "FAST" : "FACTORY");
            applyServoRam(bus, out, true, false);
        }
        return;
    }
}

// Benched pack voltage for the beacon (shared.h g_telemetry.vbat_mv). The armed
// loop publishes the pack from its own servo reads (ctrl_task.cpp publish) and
// benched it publishes nothing, so without this the beacon's vbat -- the
// console's header voltage and its Checks pack row -- is the last armed tick's
// pack, or 0 since boot. Once a second, when the CLI owns an idle bus (no pose
// stream, no bench balance): register 62 of ONE fitted servo, the next one in
// bus order each time a read fails, so a dead bus costs one reply timeout a
// second and a single silent servo does not blind it. 0 means no answer
// (ctrl_task's rule): the last reading stands.
static TickType_t s_bench_vbat_next = 0;
static int s_bench_vbat_bus = 0;
void benchVbatTickImpl() {
    const TickType_t now = xTaskGetTickCount();
    if (now < s_bench_vbat_next) return;
    s_bench_vbat_next = now + pdMS_TO_TICKS(1000);
    if (robot::g_mode_request.load() != robot::Mode::kBench || robot::g_ctrl_owns_bus.load() ||
        !robot::g_bus || s_traj_active || s_bal.engaged())
        return;
#if BIMO_POWER_LITE
    // No servo answers with the rail off: say "no reading" (0) rather than let the
    // last one stand, and spend no reply timeout finding out.
    if (!robot::rail::busUp()) {
        robot::g_telemetry.vbat_mv.store(0);
        return;
    }
#endif
    const obs::Calibration& cal = robot::calibration();
    for (int k = 0; k < obs::kNumBusJoints; ++k) {
        const int b = (s_bench_vbat_bus + k) % obs::kNumBusJoints;
        if (!cal.fitted[b]) continue;
        uint8_t dv = 0;
        if (robot::g_bus->readVoltageDeciVolts(obs::kBusServoId[b], dv) == scsbus::Status::kOk &&
            dv != 0) {
            robot::g_telemetry.vbat_mv.store(static_cast<uint16_t>(dv * 100u));
            s_bench_vbat_bus = b;
        } else {
            s_bench_vbat_bus = (b + 1) % obs::kNumBusJoints;
        }
        return;
    }
}

// `servocfg [fast|factory]` -- show / set the STS3215 response config (RAM regs 85/81).
void cmdServocfg(Sink out, int argc, char** argv) {
    if (argc >= 2 && tetherOnly(out, "`servocfg fast|factory` rewrites servo registers")) return;
    scsbus::Bus* bus = claimBus(out);
    if (!bus) return;
    if (argc >= 2 && !strcmp(argv[1], "fast")) s_servo_fast = true;
    else if (argc >= 2 && !strcmp(argv[1], "factory")) s_servo_fast = false;
    applyServoRam(bus, out, argc >= 2, true);
    say(out, "servocfg: re-applied %lu time(s) since boot after a servo power cycle\r\n",
        static_cast<unsigned long>(s_servo_reapplied));
}

void cmdGains(Sink out, int argc, char** argv) {
    scsbus::Bus* bus = claimBus(out);
    if (!bus) return;
    if (argc == 1) {
        checkGains(bus, out, true);
        return;
    }
    const long id = num(argv[1]);
    if (id < 0 || id > scsbus::kMaxId) {
        out("gains: id must be 0-253 (one servo; never broadcast)\r\n");
        return;
    }
    const uint8_t sid = static_cast<uint8_t>(id);
    const scsbus::GainExpect* e = robot::expectedGainsFor(sid);
    if (argc == 2) {
        scsbus::PositionGains g{0, 0};
        uint8_t i_gain = 0;
        const scsbus::Status st = scsbus::readPositionGains(*bus, sid, g);
        if (st != scsbus::Status::kOk) {
            say(out, "id %ld: %s\r\n", id, statusName(st));
            return;
        }
        bus->readU8(sid, scsbus::kRegPosI, i_gain);
        say(out, "id %ld  P %u  D %u  I %u   expected %s", id,
            static_cast<unsigned>(g.p), static_cast<unsigned>(g.d),
            static_cast<unsigned>(i_gain), e ? "" : "(no row in servo_gains.h)");
        if (e) {
            say(out, "P %u D %u -- %s", static_cast<unsigned>(e->gains.p),
                static_cast<unsigned>(e->gains.d),
                (e->gains.p == g.p && e->gains.d == g.d) ? "ok" : "MISMATCH");
        }
        out("\r\n");
        return;
    }
    if (argc != 4) {
        out("usage: gains | gains <id> | gains <id> <P 1-254> <D 0-254>\r\n");
        return;
    }
    if (tetherOnly(out, "`gains <id> <P> <D>` writes servo EEPROM")) return;
    const long p = num(argv[2], -1), d = num(argv[3], -1);
    if (p < 1 || p > 254 || d < 0 || d > 254) {
        out("gains: P must be 1-254 and D 0-254 (factory 32/32)\r\n");
        return;
    }
    const scsbus::PositionGains want{static_cast<uint8_t>(p),
                                     static_cast<uint8_t>(d)};
    say(out, "id %ld: writing P %ld D %ld to EEPROM (torque must be OFF; "
        "no goal is written) ...\r\n", id, p, d);
    scsbus::PositionGains rb{0, 0};
    const scsbus::GainWrite r =
        scsbus::writePositionGains(*bus, sid, want, &rb, &eepromSettle);
    if (r == scsbus::GainWrite::kAckLost) {
        // #101: an EEPROM write that changes the cell can ack late or not at
        // all; the read-back and reg 55 say this one landed and is locked
        say(out, "  note: id %ld: the write's ack was lost, but the read-back "
            "matches and the EEPROM reads locked\r\n", id);
    }
    switch (r) {
        case scsbus::GainWrite::kOk:
        case scsbus::GainWrite::kAckLost:
            say(out, "id %ld: P %u D %u, verified after commit -- safe to "
                "power down\r\n", id, static_cast<unsigned>(rb.p),
                static_cast<unsigned>(rb.d));
            break;
        case scsbus::GainWrite::kTorqueOn:
            say(out, "REFUSED: id %ld has torque ON. `release %ld` first -- "
                "gains are written only to a servo that is not holding.\r\n",
                id, id);
            return;
        case scsbus::GainWrite::kTorqueUnknown:
            say(out, "REFUSED: id %ld did not answer the torque read -- "
                "nothing written\r\n", id);
            return;
        case scsbus::GainWrite::kMismatch:
            say(out, "id %ld: WROTE BUT READ BACK P %u D %u -- the EEPROM did "
                "not take it; `gains %ld` again before trusting it\r\n", id,
                static_cast<unsigned>(rb.p), static_cast<unsigned>(rb.d), id);
            return;
        default:
            say(out, "id %ld: FAILED (%s) -- EEPROM re-lock attempted; "
                "`gains %ld` to see what the servo holds\r\n", id,
                scsbus::gainWriteName(r), id);
            return;
    }
    if (!e) {
        say(out, "  note: id %ld has no row in servo_gains.h\r\n", id);
    } else if (e->gains.p != want.p || e->gains.d != want.d) {
        say(out, "  note: the robot EXPECTS P %u D %u on id %ld "
            "(servo_gains.h): arming refuses until they agree\r\n",
            static_cast<unsigned>(e->gains.p),
            static_cast<unsigned>(e->gains.d), id);
    }
}

// The arm gates after "is there a calibration", for a loop not yet running
// (re-arming a running loop re-reads nothing: the bus is ctrl's). Stores the
// verdict and returns true when the arm is refused.
bool armRefused(Sink out, bool force, bool stub_forced) {
    // The compiled-in net must be a policy. A policy profile (BIMO_POLICY,
    // tools/policy_profile.py) may carry an untrained test net while its plant has
    // no deployable one -- it exists to golden-test this path, and it drives
    // every joint across its full range at random.
    // cppcheck-suppress knownConditionTrueFalse -- generated per build.
    if (policy::kWeightsArePlaceholder) {
        robot::g_arm_result.store(
            static_cast<uint8_t>(linkproto::ArmResult::kRefusedPolicy));
        say(out, "REFUSED: the compiled-in net (%s) is a placeholder / "
            "untrained test net, not a policy -- build and flash real "
            "weights (docs/training.md section 9)\r\n", policy::kWeightsRun);
        return true;
    }
    // An int8 image checks its own net at boot (policy::init): the forward
    // pass must reproduce the generator's numpy action. If it does not, the
    // image is not running the net it was built from.
    if (!policy::status().selftest_ok) {
        robot::g_arm_result.store(
            static_cast<uint8_t>(linkproto::ArmResult::kRefusedPolicy));
        say(out, "REFUSED: the policy self-test failed at boot (action err "
            "%.3g) -- `nettime` shows the details; do not run this image\r\n",
            static_cast<double>(policy::status().selftest_err));
        return true;
    }
    // No IMU at boot: the stub reads level and still, so no guard would ever
    // trip. An IMU that has stopped answering: the armed loop would end the run
    // on its first tick (imu::lost). One that is only just back: give its
    // attitude a second. DISARMED_FALL, as that end reports: the wireless
    // verdict has no name for an IMU.
    {
        imu::Sample smp{};
        uint32_t age = 0, steady = 0;
        const bool have = robot::peekImu(smp, &age, &steady) && smp.valid;
        const bool stub = robot::onboardImu() == nullptr;
        const imu::ArmCheck ic = imu::armCheck(stub, stub_forced, have, age, steady);
        if (ic != imu::ArmCheck::kOk) {
            robot::g_arm_result.store(
                static_cast<uint8_t>(linkproto::ArmResult::kDisarmedFall));
        }
        switch (ic) {
            case imu::ArmCheck::kStub:
                out("REFUSED: no IMU answered at boot, so this runs on the STUB, which reads level even in a fall\r\n");
                out("  `imu reinit`, then arm again. A bench board without an IMU: `run stub force`\r\n");
                return true;
            case imu::ArmCheck::kNoSample:
                out("REFUSED: no sample from the IMU yet -- `imu`, `imu reinit`\r\n");
                return true;
            case imu::ArmCheck::kSilent:
                say(out, "REFUSED: no new reading from the IMU for %lu ms -- `imu`, "
                    "`imu reinit`\r\n", static_cast<unsigned long>(age));
                return true;
            case imu::ArmCheck::kJustBack:
                say(out, "REFUSED: the IMU has answered for only %lu ms -- arm again "
                    "after a second\r\n", static_cast<unsigned long>(steady));
                return true;
            case imu::ArmCheck::kOk:
                break;
        }
        if (stub) out("FORCED: on the IMU STUB, which always reads level -- no guard will see a fall\r\n");
    }
    // Every joint the policy drives must be fitted: the loop reads and writes
    // fitted servos only, and a policy joint that is not on the wire would be
    // fed a stale angle forever.
    const obs::Calibration& cal = robot::calibration();
    for (int j = 0; j < obs::kNumJoints; ++j) {
        if (cal.fitted[obs::policyToBus(j)]) continue;
        robot::g_arm_result.store(
            static_cast<uint8_t>(linkproto::ArmResult::kRefusedNoCal));
        say(out, "REFUSED: %s (id %d) drives the policy but is NOT FITTED "
            "in the calibration -- `cal zero %s` or `cal fit %s 1`, then "
            "`cal save`\r\n", obs::kJointNames[j],
            static_cast<int>(obs::kServoId[j]), obs::kJointNames[j],
            obs::kJointNames[j]);
        return true;
    }
    const int seam = force ? 0 : saySeamFaults(out, cal);
    if (seam > 0) {
        robot::g_arm_result.store(
            static_cast<uint8_t>(linkproto::ArmResult::kRefusedNoCal));
        sayMisfit(out, seam, "run force");
        return true;
    }
#if BIMO_POWER_LITE
    // The gates that need no servo have passed; now they need power.
    bool rail_powered = false;
    if (!railEnsureUp(out, rail_powered)) {
        robot::g_arm_result.store(static_cast<uint8_t>(linkproto::ArmResult::kRailDown));
        return true;
    }
#endif
    // Gains are registers (AGENTS.md): read every fitted servo's 21/22 back
    // before handing it the loop. A servo that is silent or reset refuses.
    scsbus::Bus* bus = claimBus(out);
    if (!bus || !checkGains(bus, out, false)) {
#if BIMO_POWER_LITE
        if (rail_powered) railBenchDone();    // this refused arm powered it: undo that
#endif
        robot::g_arm_result.store(
            static_cast<uint8_t>(linkproto::ArmResult::kRefusedGains));
        out("REFUSED: position-loop gains not verified (see above; "
            "`gains` for the table)\r\n");
        return true;
    }
    // Does the calibration fit the body (`home`'s check, #454)? A joint half a
    // turn from its zero would be driven that half turn. The arms are not
    // judged, so not read. A servo that answered the gain check and is silent
    // now cannot be judged, and counts as a misfit.
    if (!force) {
        int misfits = 0;
        for (int b = 0; b < obs::kNumBusJoints; ++b) {
            if (!cal.fitted[b] || robot::isArmBusJoint(b)) continue;
            int32_t cur = 0;
            scsbus::Status st = scsbus::Status::kTimeout;
            for (int i = 0; i < 3 && st != scsbus::Status::kOk; ++i) {
                st = bus->readPosition(obs::kBusServoId[b], cur);
            }
            if (st != scsbus::Status::kOk) {
                say(out, "  %s (id %d): no position (%s)\r\n", obs::kBusJointNames[b],
                    obs::kBusServoId[b], statusName(st));
                ++misfits;
            } else if (sayTooFar(out, b, cal, cur)) {
                ++misfits;
            }
        }
        if (misfits > 0) {
#if BIMO_POWER_LITE
            if (rail_powered) railBenchDone();
#endif
            robot::g_arm_result.store(
                static_cast<uint8_t>(linkproto::ArmResult::kRefusedNoCal));
            sayMisfit(out, misfits, "run force");
            return true;
        }
    }
    return false;
}

// `force` (typed `run force`, so the tether only) skips the check that the
// calibration fits the body, as `home force` does. `stub_forced` (`run stub
// force`) lets this one arm through on the IMU stub. Neither skips another gate.
void cmdMode(Sink out, bool run, bool force = false, bool stub_forced = false) {
    if (run && tetherOnly(out, "arming is the commander's ARM edge")) return;
    if (run) { balStop(out, "arming"); trimStop(out, "arming"); }
    // A typed or wireless `bench` while HOLDING after a flail/soft stop means
    // "limp, now" -- every other way out of a run releases torque, and the
    // docs teach `bench` as the tethered E-stop.
    if (!run && s_hold_pending && robot::g_mode_request.load() == robot::Mode::kBench &&
        !robot::g_ctrl_owns_bus.load() && robot::g_bus) {
        robot::g_bus->torqueEnable(scsbus::kBroadcastId, false);
        out("hold released: torque OFF\r\n");
    }
    // No valid as-built calibration, no run. The default Calibration (zero
    // 2048, dir +1) is exactly the raw-middle pose that broke the feet on
    // 2026-08-02, and a stored blob measured under a different servo map is
    // invalidated at load (cal_store.h v2) for the same reason.
    if (run && !robot::g_cal_from_nvs) {
        // Publish the verdict BEFORE printing it. Over the radio this atomic
        // is the only way the refusal reaches the operator -- `out` is the
        // tether, and a wireless arm has nobody watching it (shared.h
        // g_arm_result; the beacon in wifi_link.cpp carries it).
        robot::g_arm_result.store(
            static_cast<uint8_t>(linkproto::ArmResult::kRefusedNoCal));
        out("REFUSED: no as-built calibration in NVS (missing, or "
            "invalidated by a servo-map change). Run the `cal` workflow "
            "first -- driving the loop on 2048-defaults twists the robot.\r\n");
        return;
    }
    if (run && robot::g_mode_request.load() != robot::Mode::kRun &&
        armRefused(out, force, stub_forced)) {
        return;
    }
    s_hold_pending = false;     // not before: a refused arm leaves a held robot held, and still watched
    robot::g_arm_result.store(
        static_cast<uint8_t>(linkproto::ArmResult::kAccepted));
    // A fresh arm is the deliberate clear of a fall latch (ctrl resets its own
    // at the handover; this is the bench Detector's, fallguard.h).
    if (run) fallClear("armed");
    robot::g_mode_request.store(run ? robot::Mode::kRun : robot::Mode::kBench);
#if BIMO_POWER_LITE
    s_rail_typed = false;
    // A disarm takes the rail, typed `rail on` included, and is the disabled
    // command that lets go of a released E-stop's latch.
    if (!run) robot::rail::requestDisarm();
#endif
    out(run ? "control loop armed -- bus handed to core 1\r\n"
            : "benched -- control loop released torque and gave up the bus\r\n");
}

void cmdRun(Sink out, int argc, char** argv) {
    const robot::RunArgs a = robot::parseRun(argc, argv);
    if (!a.ok) {
        out("NOT armed. usage: run [force] [stub force]\r\n");
        return;
    }
    cmdMode(out, true, a.force, a.stub);
}


// -- calibration -----------------------------------------------------------
//
// Two mechanisms exist and they are NOT interchangeable; docs/bringup.md
// records the split:
//   `middle <id>`  writes the SERVO's own offset (reg 40 <- 128). Coarse zero,
//                  lives in the servo's EEPROM, travels with the servo, and
//                  survives reflashing the board.
//   `cal ...`      writes the FIRMWARE's offset (NVS). Fine trim on top, plus
//                  the per-joint direction sign, which the servo cannot
//                  express at all.
// Use `middle` first at the CAD-neutral pose, then `cal zero` to absorb the
// residual the horn splines cannot -- the ST3215 horn seats on discrete teeth,
// so a purely mechanical zero is never exact. The calibration is in the
// plant's frame (zero_steps = the tick at plant 0); `cal zero` latches the
// HOME pose (home_pose.h), which is plant 0 for the legs and the neck and
// the fold for the arms, so it stores zero = pos - dir x home angle.

// Refuse a leg or neck zero whose envelope crosses the encoder's 0/4095 seam
// (cal_guard.h): the clamp would cut the joint's range there, and past the seam
// its reading jumps a turn. True when refused; `force` accepts it, and says so.
static bool zeroAcrossSeam(Sink out, int b, int32_t zero, int dir, bool force) {
    int32_t lo = 0, hi = 0;
    if (robot::envelopeOnEncoder(b, zero, dir, lo, hi)) return false;
    say(out, "  %-12s zero %ld puts its range at %ld..%ld, across the encoder's "
        "0/4095 seam -- %s\r\n", obs::kBusJointNames[b], static_cast<long>(zero),
        static_cast<long>(lo), static_cast<long>(hi), force ? "FORCED" : "REFUSED");
    if (force) return false;
    out("    left unchanged: at the stand, `middle <id>`, then `cal zero` (or add "
        "`force`)\r\n");
    return true;
}

void cmdCal(Sink out, int argc, char** argv) {
    // Joints are named by joint name (`L_knee`) or servo ID (`7`); rows are
    // bus joints, bus order (obs/bus_map.h).
    obs::Calibration& cal = robot::calibration();
    if (argc < 2 || !strcmp(argv[1], "show")) {
        for (int b = 0; b < obs::kNumBusJoints; ++b) {
            say(out, "  %-12s id %2d  zero %4ld  dir %+d  %s\r\n",
                obs::kBusJointNames[b], obs::kBusServoId[b],
                static_cast<long>(cal.zero_steps[b]), cal.dir[b],
                cal.fitted[b] ? "fitted" : "NOT FITTED");
        }
        if (saySeamFaults(out, cal) > 0) out("  `home` and `run` refuse until that is fixed\r\n");
        say(out, "%s\r\n", robot::g_cal_from_nvs
                                ? "loaded from NVS at boot"
                                : "DEFAULTS -- nothing stored (cal save)");
        return;
    }
    if (tetherOnly(out, "`cal` changes the calibration")) return;
    if (!strcmp(argv[1], "zero")) {
        scsbus::Bus* bus = claimBus(out);
        if (!bus) return;
        // Latch wherever the joints are RIGHT NOW as the HOME pose (plant 0
        // for the legs and the neck; the arms folded, home_pose.h). Only
        // correct when the robot is physically held there, and for an arm
        // only once its `cal dir` is right (the home angle is not 0). With no
        // joint named, every bus joint is tried, and the answer also sets
        // the fitted set: a servo that replies is fitted, one that does not
        // is marked NOT FITTED (a 10-servo prototype comes out as its ten leg joints).
        // An arm that is NOT FITTED is skipped: its row is not known to be in
        // the plant's frame (a v3 blob, the defaults, `cal reset`; #368), and
        // only `cal set` fits an arm. A fitted arm is re-trimmed in place.
        const bool force = argc >= 3 && !strcmp(argv[argc - 1], "force");
        int only = -1;
        if (argc >= (force ? 4 : 3)) {
            only = parseBusJoint(argv[2]);
            if (only < 0) {
                say(out, "cal zero: no joint '%s' (a joint name or a servo "
                    "ID)\r\n", argv[2]);
                return;
            }
        }
        int done = 0;
        for (int b = 0; b < obs::kNumBusJoints; ++b) {
            if (only >= 0 && b != only) continue;
            if (robot::isArmBusJoint(b) && !cal.fitted[b]) {
                say(out, "  %-12s NOT FITTED -- left unchanged: an arm is fitted "
                    "only by `cal set <joint> <plant-0 zero> <dir>` (#368)\r\n",
                    obs::kBusJointNames[b]);
                continue;
            }
            int32_t pos = 0;
            if (bus->readPosition(obs::kBusServoId[b], pos) !=
                scsbus::Status::kOk) {
                if (only < 0) {
                    cal.fitted[b] = 0;
                    say(out, "  %-12s NO REPLY -- marked NOT FITTED\r\n",
                        obs::kBusJointNames[b]);
                } else {
                    say(out, "  %-12s NO REPLY -- left unchanged\r\n",
                        obs::kBusJointNames[b]);
                }
                continue;
            }
            const int32_t zero = robot::zeroFromHomeTicks(b, pos, cal.dir[b]);
            if (zero < 0 || zero > 4095) {
                // Plant 0 is off the encoder from here: re-centre the servo
                // (`middle`) nearer the middle of the joint's range first.
                say(out, "  %-12s at %ld, home %.0f deg (dir %+d) puts plant 0 "
                    "at %ld, off the encoder -- left unchanged\r\n",
                    obs::kBusJointNames[b], static_cast<long>(pos),
                    static_cast<double>(robot::kHomeDeg[b]), cal.dir[b],
                    static_cast<long>(zero));
                continue;
            }
            if (zeroAcrossSeam(out, b, zero, cal.dir[b], force)) continue;
            cal.zero_steps[b] = zero;
            cal.fitted[b] = 1;
            ++done;
            if (robot::kHomeDeg[b] != 0.0f) {
                say(out, "  %-12s zero <- %ld (home %.0f deg at %ld, dir %+d)\r\n",
                    obs::kBusJointNames[b], static_cast<long>(zero),
                    static_cast<double>(robot::kHomeDeg[b]),
                    static_cast<long>(pos), cal.dir[b]);
            } else {
                say(out, "  %-12s zero <- %ld\r\n", obs::kBusJointNames[b],
                    static_cast<long>(zero));
            }
        }
        say(out, "%d joint(s) zeroed -- NOT saved yet, run `cal save`\r\n",
            done);
        return;
    }
    if (!strcmp(argv[1], "dir") && argc >= 4) {
        if (!claimBus(out)) return;           // writer-vs-ctrl-reader guard
        const int b = parseBusJoint(argv[2]);
        const long d = num(argv[3], 0);
        if (b < 0 || (d != 1 && d != -1)) {
            out("usage: cal dir <joint name|servo id> <1|-1> [force]\r\n");
            return;
        }
        const bool force = argc >= 5 && !strcmp(argv[4], "force");
        if (zeroAcrossSeam(out, b, cal.zero_steps[b], static_cast<int>(d), force)) return;
        cal.dir[b] = static_cast<int8_t>(d);
        say(out, "%s dir <- %+ld -- run `cal save`\r\n",
            obs::kBusJointNames[b], d);
        return;
    }
    if (!strcmp(argv[1], "set") && argc >= 5) {
        // Type a row of docs/servo-map.md's as-built table straight in --
        // recovery path when the robot cannot be posed (e.g. broken parts).
        if (!claimBus(out)) return;           // writer-vs-ctrl-reader guard
        const int b = parseBusJoint(argv[2]);
        const long z = num(argv[3], -1);
        const long d = num(argv[4], 0);
        if (b < 0 || z < 0 || z > 4095 || (d != 1 && d != -1)) {
            out("usage: cal set <joint name|servo id> <zero 0-4095> <1|-1> [force]\r\n");
            return;
        }
        const bool force = argc >= 6 && !strcmp(argv[5], "force");
        if (zeroAcrossSeam(out, b, static_cast<int32_t>(z), static_cast<int>(d), force)) return;
        cal.zero_steps[b] = static_cast<int32_t>(z);
        cal.dir[b] = static_cast<int8_t>(d);
        cal.fitted[b] = 1;
        say(out, "%s zero <- %ld dir <- %+ld (fitted) -- run `cal save`\r\n",
            obs::kBusJointNames[b], z, d);
        return;
    }
    if (!strcmp(argv[1], "fit") && argc >= 4) {
        // Say by hand which servos this robot carries: the loop, `pose`,
        // `home`, `ping` and the gain check touch fitted servos only.
        if (!claimBus(out)) return;           // writer-vs-ctrl-reader guard
        const int b = parseBusJoint(argv[2]);
        const long f = num(argv[3], -1);
        if (b < 0 || (f != 0 && f != 1)) {
            out("usage: cal fit <joint name|servo id> <0|1>\r\n");
            return;
        }
        if (f == 1 && robot::isArmBusJoint(b) && !cal.fitted[b]) {
            // Its row is not known to be in the plant's frame (#368): `home`
            // would drive it to a plant angle it does not mean.
            say(out, "REFUSED: %s is fitted only by `cal set <joint> <plant-0 "
                "zero> <dir>` (docs/servo-map.md 3.2, #368)\r\n",
                obs::kBusJointNames[b]);
            return;
        }
        cal.fitted[b] = static_cast<uint8_t>(f);
        say(out, "%s %s -- run `cal save`\r\n", obs::kBusJointNames[b],
            f ? "fitted" : "NOT FITTED");
        return;
    }
    if (!strcmp(argv[1], "migrate")) {
        // Normally unnecessary -- boot migrates a v2 blob, and a v1 blob that
        // matches the compiled as-built table (asbuilt_cal.h), to v4 by
        // itself. This is the manual path for everything else: a v1 blob
        // with UNKNOWN values loads into the live cal only, and a human
        // decides before `cal save`.
        if (!claimBus(out)) return;
        obs::Calibration old;
        if (!robot::calLoadV1(old)) {
            out("no readable v1 blob in NVS (already v2/v3/v4, empty, or corrupt)\r\n");
            return;
        }
        cal = old;
        if (robot::calIsAsBuilt(cal)) {
            const bool ok = robot::calSave(cal);
            robot::g_cal_from_nvs = ok;
            say(out, "v1 blob matches the as-built table -- saved as v4: "
                "%s\r\n", ok ? "ok" : "FAILED");
            return;
        }
        robot::g_cal_from_nvs = false;        // not blessed until saved as v4
        for (int b = 0; b < obs::kNumBusJoints; ++b) {
            if (!cal.fitted[b]) continue;
            say(out, "  %-12s id %2d  zero %4ld  dir %+d\r\n",
                obs::kBusJointNames[b], obs::kBusServoId[b],
                static_cast<long>(cal.zero_steps[b]), cal.dir[b]);
        }
        // Loaded all the same, for the human to correct: `home` and `run`
        // refuse for these joints, saved or not.
        if (saySeamFaults(out, cal) > 0) {
            out("  re-zero the joint(s) above (`middle <id>`, `cal zero <joint>`): "
                "`home` and `run` refuse for them\r\n");
        }
        out("v1 blob does NOT match asbuilt_cal.h -- loaded into the LIVE\r\n"
            "cal only. Verify against docs/servo-map.md, then `cal save`,\r\n"
            "or recalibrate.\r\n");
        return;
    }
    if (!strcmp(argv[1], "save")) {
        const bool ok = robot::calSave(cal);
        robot::g_cal_from_nvs = ok;
        say(out, "cal save: %s\r\n", ok ? "ok" : "FAILED");
        return;
    }
    if (!strcmp(argv[1], "load")) {
        if (!claimBus(out)) return;
        obs::Calibration fresh;
        const bool ok = robot::calLoad(fresh);
        const bool force = argc >= 3 && !strcmp(argv[2], "force");
        if (ok && saySeamFaults(out, fresh) > 0 && !force) {
            out("cal load: REFUSED, the live calibration is unchanged (`cal load force` "
                "loads it anyway)\r\n");
            return;
        }
        if (ok) { cal = fresh; robot::g_cal_from_nvs = true; }
        say(out, "cal load: %s\r\n", ok ? "ok" : "nothing stored");
        return;
    }
    if (!strcmp(argv[1], "reset")) {
        if (!claimBus(out)) return;
        cal = obs::Calibration();
        robot::calUnfitArms(cal);     // 2048 is no plant-frame arm row (#368)
        robot::calErase();
        robot::g_cal_from_nvs = false;
        out("cal reset to defaults (zero 2048, dir +1; the legs and neck fitted, "
            "the arms NOT FITTED until `cal set`) and erased\r\n");
        return;
    }
    out("usage: cal [show] | zero [joint] | dir <joint> <1|-1> | set <joint> <zero> <1|-1>\r\n"
        "       | fit <joint> <0|1> | migrate | save | load | reset   (joint = name or servo id)\r\n"
        "       zero, dir, set and load take a last `force`: accept a range across the encoder's seam\r\n");
}

#if BIMO_POWER_LITE
// The rail's status: `stat` and `rail`. The fields issue #109 will carry in the beacon.
// Why the ESP32 last reset (esp_reset_reason): a brown-out (the 3.3 V logic sagged, e.g.
// by the servos' inrush) reads differently from a panic, the task watchdog or a power-on.
static const char* resetReasonName(esp_reset_reason_t r) {
    switch (r) {
        case ESP_RST_POWERON: return "power-on";
        case ESP_RST_EXT: return "external pin";
        case ESP_RST_SW: return "software restart";
        case ESP_RST_PANIC: return "PANIC (abort, assert or exception)";
        case ESP_RST_INT_WDT: return "interrupt watchdog";
        case ESP_RST_TASK_WDT: return "task watchdog";
        case ESP_RST_WDT: return "other watchdog";
        case ESP_RST_DEEPSLEEP: return "deep sleep";
        case ESP_RST_BROWNOUT: return "BROWN-OUT (supply sagged)";
        case ESP_RST_SDIO: return "SDIO";
        default: return "unknown";
    }
}

static void railStatus(Sink out) {
    const robot::rail::Snapshot r = robot::rail::snapshot();
    char volts[16];
    snprintf(volts, sizeof volts, "%.2f V", static_cast<double>(r.rail_mv) / 1000.0);
    say(out, "rail: %s  SERVO_EN %s  RAIL_V %s  ESTOP_N %s%s\r\n", railguard::stateName(r.state),
        r.servo_en ? "high" : "low", r.rail_valid ? volts : "NO READING",
        r.estop_pressed ? "high (STOP)" : "low (RUN)", r.estop_latched ? ", E-stop LATCHED" : "");
    say(out, "  fault %s; last drop: %s\r\n", railguard::faultName(r.fault),
        railguard::dropName(r.last_drop));
    say(out, "  last reset: %s\r\n", resetReasonName(esp_reset_reason()));
}

// The rail's changes, on the tether and in the recording (Ev::kRail: a = State,
// b = Fault, text says); and bench motion stops when the servos lose power. Every
// housekeeping tick.
static robot::rail::Snapshot s_rail_seen;
void railTickImpl(Sink out) {
    const robot::rail::Snapshot r = robot::rail::snapshot();
    const bool changed = r.state != s_rail_seen.state || r.fault != s_rail_seen.fault ||
                         r.estop_latched != s_rail_seen.estop_latched;
    if (!changed) return;
    const robot::rail::Snapshot was = s_rail_seen;
    s_rail_seen = r;
    const char* what = "";
    char msg[120];
    if (r.state == railguard::State::kOn && was.state != railguard::State::kOn) {
        snprintf(msg, sizeof msg, "rail: ON at %.1f V", static_cast<double>(r.rail_mv) / 1000.0);
        what = msg;
    } else if (r.state == railguard::State::kOff && was.state != railguard::State::kOff) {
        snprintf(msg, sizeof msg, "rail: OFF (%s)", railguard::dropName(r.last_drop));
        what = msg;
    }
    if (what[0]) {
        robot::flight::event(flightrec::Ev::kRail, what, static_cast<int32_t>(r.state),
                             static_cast<int32_t>(r.fault));
        say(out, "%s\r\n", what);
    }
    if (r.fault != was.fault && r.fault != railguard::Fault::kNone) {
        snprintf(msg, sizeof msg, "rail FAULT: %s", railguard::faultName(r.fault));
        robot::flight::event(flightrec::Ev::kRail, msg, static_cast<int32_t>(r.state),
                             static_cast<int32_t>(r.fault));
        say(out, "%s\r\n", msg);
        if (r.fault == railguard::Fault::kStuck) {
            out("  THE E-STOP MAY NOT CUT THE SERVOS. Arming is refused. Torque off; turn the "
                "main switch off and check K1. `rail clear` once the rail has fallen.\r\n");
            // With K1 shut the servos are listening whatever SERVO_EN says.
            if (robot::g_mode_request.load() == robot::Mode::kBench && !robot::g_ctrl_owns_bus.load() &&
                robot::g_bus) {
                robot::g_bus->torqueEnable(scsbus::kBroadcastId, false);
            }
        }
    }
    if (r.estop_latched && !was.estop_latched) {
        robot::flight::event(flightrec::Ev::kRail, "E-stop latched", static_cast<int32_t>(r.state),
                             static_cast<int32_t>(r.fault));
        out("E-STOP: latched. RUN does not re-power the rail: back to RUN, a disarm (`bench`, or "
            "ARM off), then arm.\r\n");
    }
    // The servos just lost power: nothing streams to them any more.
    if (was.state == railguard::State::kOn && r.state != railguard::State::kOn) {
        // A home it cut short still owes the beacon a verdict.
        if (s_home_pending) {
            robot::g_arm_result.store(static_cast<uint8_t>(
                r.last_drop == railguard::DropWhy::kOperatorStop ? linkproto::ArmResult::kDisarmedStop
                                                                 : linkproto::ArmResult::kRailDown));
        }
        s_rail_typed = false;
        s_traj_active = false;
        s_trace_on = false;
        s_home_pending = false;
        s_hold_pending = false;
        balStop(out, "rail off");
    }
}

// `rail` status | on | off | clear | panic. Over Wi-Fi: status, on and off (Tom 2026-11-21).
// `clear` (a STUCK RAIL fault is acknowledged at the robot) and `panic` (a deliberate
// crash) stay on the tether. The interlocks below do not look at the transport.
void cmdRail(Sink out, int argc, char** argv) {
    if (argc >= 2 && (!strcmp(argv[1], "clear") || !strcmp(argv[1], "panic")) &&
        tetherOnly(out, "`rail clear` and `rail panic`")) {
        return;
    }
    if (argc >= 2 && !strcmp(argv[1], "on")) {
        if (robot::g_mode_request.load() != robot::Mode::kBench || robot::g_ctrl_owns_bus.load()) {
            out("busy: armed, the rail is the loop's -- `bench` first\r\n");
            return;
        }
        bool powered = false;
        if (railEnsureUp(out, powered)) {
            s_rail_typed = true;
            out(powered ? "rail on: stays on until `rail off`, `bench` or a drop; torque is OFF\r\n"
                        : "rail already on: stays on until `rail off`, `bench` or a drop\r\n");
        }
    } else if (argc >= 2 && !strcmp(argv[1], "off")) {
        if (robot::g_mode_request.load() != robot::Mode::kBench || robot::g_ctrl_owns_bus.load()) {
            out("busy: armed -- `bench` disarms and takes the rail\r\n");
            return;
        }
        s_rail_typed = false;
        robot::rail::requestDisarm();
    } else if (argc >= 2 && !strcmp(argv[1], "clear")) {
        out(robot::rail::requestClearFault() ? "rail: fault cleared\r\n"
                                             : "rail: refused -- the rail is still up (or no reading)\r\n");
    } else if (argc >= 2 && !strcmp(argv[1], "panic")) {
        // The bench check of the fail-safe (pcb/power-lite/README.md): the rail must drop
        // the moment this prints, not when the board has finished rebooting.
        if (robot::g_mode_request.load() != robot::Mode::kBench || robot::g_ctrl_owns_bus.load()) {
            out("busy: not while armed\r\n");
            return;
        }
        out("rail panic: aborting now\r\n");
        vTaskDelay(pdMS_TO_TICKS(50));
        abort();
    }
    railStatus(out);
}
#endif

#if BIMO_LEG_ODOM
// The leg odometry's lines in `stat`, and `stat odom [reset|time|tether]` (leg_odom.h). Forms of `stat` and not
// a word of their own: `stat` is already allowed over Wi-Fi, benched and armed, and these touch RAM only.
void odomStatus(Sink out) {
    robot::odom::Status s;
    robot::odom::getStatus(s);
    say(out, "leg odom: x %.4f  y %.4f m  yaw %.2f deg  left share %.2f%s\r\n",
        static_cast<double>(s.x), static_cast<double>(s.y), static_cast<double>(s.yaw) * 57.29578,
        static_cast<double>(s.share), s.reset_pending ? "  (reset waits for the next tick)" : "");
    say(out, "  ticks %lu, held %lu (a reading missing or not a number)\r\n",
        static_cast<unsigned long>(s.ticks), static_cast<unsigned long>(s.held));
    static const char* const kLoop[robot::odom::kLoops] = {"armed", "bench"};
    for (int i = 0; i < robot::odom::kLoops; ++i) {
        say(out, "  cost %s: mean %.1f  max %lu us  over %lu ticks\r\n", kLoop[i],
            static_cast<double>(s.cost[i].mean_us), static_cast<unsigned long>(s.cost[i].max_us),
            static_cast<unsigned long>(s.cost[i].n));
    }
    if (robot::g_mode_request.load() == robot::Mode::kBench && !robot::flight::enabled()) {
        out("  benched with `rec` off: nothing reads the servos, so the pose stands still\r\n");
    }
    say(out, "  link: behind each beacon on the radio; on the tether %s (`stat odom tether on|off`)\r\n",
        robot::odom::tether() ? "too" : "off");
}

void cmdStatOdom(Sink out, int argc, char** argv) {
    if (argc == 2) {
        odomStatus(out);
        return;
    }
    if (argc == 3 && !strcmp(argv[2], "reset")) {
        robot::odom::requestReset();
        out("leg odom: pose, counters and costs to zero at the next tick\r\n");
        return;
    }
    if (argc == 4 && !strcmp(argv[2], "tether") && (!strcmp(argv[3], "on") || !strcmp(argv[3], "off"))) {
        robot::odom::setTether(!strcmp(argv[3], "on"));
        say(out, "leg odom: the pose goes %s the tether's commander (until a restart)\r\n",
            robot::odom::tether() ? "to" : "no longer to");
        return;
    }
    if (argc == 3 && !strcmp(argv[2], "time")) {
        // A few ms of arithmetic with the bench lock held: not under a moving
        // robot. It times core 0; both loops that tick it run on core 1.
        if (robot::g_mode_request.load() != robot::Mode::kBench || robot::g_ctrl_owns_bus.load() ||
            s_traj_active || s_track_on || s_trace_on) {
            out("busy: armed, or the bench loop is playing\r\n");
            return;
        }
        constexpr int kPasses = 50;
        const robot::odom::Cost c = robot::odom::timeTicks(kPasses);
        if (c.n == 0) {
            out("leg odom: the timing walk held a tick -- no number\r\n");
            return;
        }
        say(out, "leg odom: one tick's arithmetic mean %.1f  max %lu us over %lu ticks (core %d)\r\n",
            static_cast<double>(c.mean_us), static_cast<unsigned long>(c.max_us),
            static_cast<unsigned long>(c.n), static_cast<int>(xPortGetCoreID()));
        return;
    }
    out("usage: stat odom [reset|time|tether on|tether off]\r\n");
}
#endif

void cmdStat(Sink out) {
    say(out, "ticks %lu  late %lu (%u%%)  worst %lu us  state %u  "
             "servo_err 0x%04X\r\n",
        static_cast<unsigned long>(robot::g_telemetry.ticks.load()),
        static_cast<unsigned long>(robot::g_telemetry.overruns.load()),
        static_cast<unsigned>(robot::g_telemetry.loop_late_pct.load()),
        static_cast<unsigned long>(robot::g_telemetry.worst_tick_us.load()),
        static_cast<unsigned>(robot::g_telemetry.state.load()),
        static_cast<unsigned>(robot::g_telemetry.servo_err.load()));
    say(out, "  phases us: read %lu  imu %lu  obs %lu  net %lu  write %lu  "
             "other %lu\r\n",
        static_cast<unsigned long>(robot::g_telemetry.us_read.load()),
        static_cast<unsigned long>(robot::g_telemetry.us_imu.load()),
        static_cast<unsigned long>(robot::g_telemetry.us_obs.load()),
        static_cast<unsigned long>(robot::g_telemetry.us_net.load()),
        static_cast<unsigned long>(robot::g_telemetry.us_write.load()),
        static_cast<unsigned long>(robot::g_telemetry.us_other.load()));
#if BIMO_LEG_ODOM
    odomStatus(out);
#endif
    say(out, "  imu sampler: %lu samples, %lu failures (%d ms period, tick-averaged gyro)\r\n",
        static_cast<unsigned long>(robot::imuSampleTotal()),
        static_cast<unsigned long>(robot::imuSampleFailures()), robot::kImuPeriodMs);
    say(out, "policy: %s, %d joints, obs %d, run %s\r\n",
        policy::kWeightsArePlaceholder ? "PLACEHOLDER WEIGHTS" : "exported",
        obs::kNumJoints, obs::kObsDim, obs::kRunName);
    {
        const policy::Status& ps = policy::status();
        say(out, "  net: %s, %u B weights, %d/%d layers in RAM, kernel %s, "
                 "self-test %s (`nettime` times it)\r\n",
            ps.quantized ? "int8" : "float", static_cast<unsigned>(ps.weight_bytes),
            ps.layers_in_ram, ps.num_layers,
            ps.quantized ? policy::kernelName(ps.kernel) : "f32",
            !ps.selftest_ran ? "n/a" : (ps.selftest_ok ? "ok" : "FAILED"));
    }
    say(out, "bus: %d of %d servos fitted (cal)\r\n",
        robot::fittedBusJoints(robot::calibration(), nullptr, nullptr),
        obs::kNumBusJoints);
    saySeamFaults(out, robot::calibration());
    // The bench loop's own task (bench_loop.h, #297): the maxima are since the
    // last `stat`, which resets them -- `stat`, walk, `stat` measures the walk.
    {
        robot::bench::Stats b{};
        robot::bench::takeStats(b);
        // Two lines: say() formats into 128 B.
        say(out, "bench loop: %lu iterations, period max %.1f ms, lock wait max %.1f ms\r\n",
            static_cast<unsigned long>(b.iterations), static_cast<double>(b.period_max_us) / 1000.0,
            static_cast<double>(b.wait_max_us) / 1000.0);
        say(out, "  (maxima since the last stat; %lu waits over 5 ms since boot)\r\n",
            static_cast<unsigned long>(b.waits_over_5ms));
        say(out, "  replies held while busy %lu, sent under the lock %lu; loop lines dropped %lu\r\n",
            static_cast<unsigned long>(b.held_writes), static_cast<unsigned long>(b.sent_locked),
            static_cast<unsigned long>(b.text_dropped));
        say(out, "  stack free: bench loop %lu B, housekeeping %lu B; heap free %lu B (min %lu B)\r\n",
            static_cast<unsigned long>(b.stack_free_bytes),
            static_cast<unsigned long>(uxTaskGetStackHighWaterMark(nullptr)),
            static_cast<unsigned long>(heap_caps_get_free_size(MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT)),
            static_cast<unsigned long>(heap_caps_get_minimum_free_size(MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT)));
    }
#if BIMO_POWER_LITE
    railStatus(out);
#endif
}

// -- obsdump ---------------------------------------------------------------
//
// The instrument for the one layer SIL cannot cover: the numbers the real
// sensors put into obs::Inputs. See obs_dump.h. This command only sets the
// mode -- the housekeeping streamer owns the UART writes and the 1.5 KB line
// buffer, so there is exactly one of each.
const char* dumpModeName(robot::ObsDumpMode m) {
    switch (m) {
        case robot::ObsDumpMode::kOff: return "off";
        case robot::ObsDumpMode::kStream: return "on";
        case robot::ObsDumpMode::kOnce: return "once";
    }
    return "?";
}

void cmdObsDump(Sink out, int argc, char** argv) {
    const bool armed = robot::g_mode_request.load() == robot::Mode::kRun;

    if (argc < 2 || !strcmp(argv[1], "show")) {
        say(out, "obsdump %s  published %lu records  loop %s\r\n",
            dumpModeName(robot::g_obs_dump.mode()),
            static_cast<unsigned long>(robot::g_obs_dump.sequence()),
            armed ? "armed" : "BENCHED");
        say(out, "  %d columns per record, ~%d Hz, prefix OBS,\r\n",
            robot::kObsDumpCols, robot::kObsDumpHz);
        out("  usage: obsdump on | off | once\r\n");
        return;
    }

    if (!strcmp(argv[1], "off")) {
        robot::g_obs_dump.setMode(robot::ObsDumpMode::kOff);
        out("obsdump off\r\n");
        return;
    }

    const bool once = !strcmp(argv[1], "once");
    if (once || !strcmp(argv[1], "on")) {
        if (!armed) {
            // Not a policy choice -- there is genuinely nothing to dump. In
            // bench mode ctrl_task warms the attitude filter and then
            // `continue`s: no servo read, no assembleFrame, no observation.
            out("obsdump: the loop is BENCHED, so it never builds an\r\n"
                "  observation -- ctrl returns before the servos are read.\r\n"
                "  `run` first (with the robot supported), then `obsdump on`.\r\n");
            return;
        }
        robot::g_obs_dump.setMode(once ? robot::ObsDumpMode::kOnce
                                       : robot::ObsDumpMode::kStream);
        // Silent on purpose: the next thing on this UART is the OBSHDR line
        // the streamer emits, so a host tool sees the column names first.
        return;
    }

    out("usage: obsdump on | off | once\r\n");
}

// -- balance ---------------------------------------------------------------
// Status, gains and log of the stance-leg roll balance (`pose ... B<L|R>`).
void cmdBalance(Sink out, int argc, char** argv) {
    if (argc >= 2 && !strcmp(argv[1], "off")) {
        if (s_bal.engaged()) balStop(out, "balance off");
        else out("balance: not engaged\r\n");
        return;
    }
    if (argc >= 2 && !strcmp(argv[1], "set")) {
        if (s_bal.engaged()) {
            out("balance set: refused while engaged -- `balance off` first\r\n");
            return;
        }
        balance::Config c;
        if (argc == 3 && !strcmp(argv[2], "default")) {
            s_bal_cfg = c;
            out("balance: gains back to the defaults\r\n");
            return;
        }
        if (argc < 6) {
            out("usage: balance set <kp> <ki> <ankle_mix> <hip_mix> [clamp_deg] [abort_deg] [kd] [decay_s] [land_s] [ilim_deg] | default\r\n");
            return;
        }
        c.kp = strtof(argv[2], nullptr);
        c.ki = strtof(argv[3], nullptr);
        c.ka = strtof(argv[4], nullptr);
        c.kh = strtof(argv[5], nullptr);
        if (argc >= 7) c.clamp_rad = strtof(argv[6], nullptr) / 57.29578f;
        if (argc >= 8) c.abort_rad = strtof(argv[7], nullptr) / 57.29578f;
        if (argc >= 9) c.kd = strtof(argv[8], nullptr);
        if (argc >= 10) c.abort_decay_s = strtof(argv[9], nullptr);
        if (argc >= 11) c.abort_land_s = strtof(argv[10], nullptr);
        if (argc >= 12) c.i_lim_rad = strtof(argv[11], nullptr) / 57.29578f;   // 0 = no I limit
        const char* bad = balance::validate(c);
        if (bad) {
            say(out, "balance set: refused (%s)\r\n", bad);
            return;
        }
        s_bal_cfg = c;
        out("balance: gains set\r\n");
    }
    if (argc >= 2 && !strcmp(argv[1], "log")) {
        say(out, "balance log: %d samples at 25 Hz (ms roll err u in 0.01 deg, rate in 0.1 deg/s)\r\n", s_bal_log_n);
        for (int k = 0; k < s_bal_log_n; ++k) {
            say(out, "BAL %u %d %d %d %d\r\n", static_cast<unsigned>(s_bal_log_ms[k]),
                static_cast<int>(s_bal_log_roll[k]), static_cast<int>(s_bal_log_err[k]),
                static_cast<int>(s_bal_log_u[k]), static_cast<int>(s_bal_log_rate[k]));
        }
        if (s_bal_abort_ms >= 0) {
            // the event, in the log's units (ms since engage, 0.01 deg): where the BAL rows above
            // show u fading and the roll after it
            say(out, "BALEVT abort %s %ld %d %d\r\n",
                s_bal.state() == balance::State::kAbortImu ? "imu" : "tip", s_bal_abort_ms,
                static_cast<int>(s_bal.abortErr() * static_cast<float>(kBalDegX100)),
                static_cast<int>(s_bal.abortU() * static_cast<float>(kBalDegX100)));
            if (s_bal_landed_ms >= 0) say(out, "BALEVT landed %ld\r\n", s_bal_landed_ms);
        }
        out("balance log end\r\n");
        return;
    }
    const double r2d = 57.29578;
    say(out, "gains    kp %.3f  ki %.3f /s  kd %.3f s  ankle x%+.2f  hip x%+.2f  clamp %.1f deg  abort %.1f deg\r\n",
        static_cast<double>(s_bal_cfg.kp), static_cast<double>(s_bal_cfg.ki),
        static_cast<double>(s_bal_cfg.kd), static_cast<double>(s_bal_cfg.ka), static_cast<double>(s_bal_cfg.kh),
        static_cast<double>(s_bal_cfg.clamp_rad) * r2d, static_cast<double>(s_bal_cfg.abort_rad) * r2d);
    say(out, "I limit  |ki*I| <= %.1f deg%s\r\n", static_cast<double>(s_bal_cfg.i_lim_rad) * r2d,
        s_bal_cfg.i_lim_rad > 0.0f ? "" : " (off)");
    say(out, "abort    u fades %.2f s, then back to the pre-lift pose over %.2f s (torque stays on)\r\n",
        static_cast<double>(s_bal_cfg.abort_decay_s), static_cast<double>(s_bal_cfg.abort_land_s));
    float roll = 0.0f;
    if (balReadRoll(&roll)) {
        // g_line is 128 bytes: keep each say() to one short line
        say(out, "roll now %+.2f deg  (+ = leaning to the robot's RIGHT)\r\n",
            static_cast<double>(roll) * r2d);
    } else {
        out("roll now unavailable: no fresh IMU attitude (`imu`)\r\n");
    }
    if (!s_bal.engaged()) {
        out("state    off (arm it with `pose ... B<L|R>`)\r\n");
        return;
    }
    say(out, "state    %s, %c stance, %.1f s since engage\r\n", balance::stateName(s_bal.state()),
        s_bal_side, static_cast<double>(pdTICKS_TO_MS(xTaskGetTickCount() - s_bal_t0)) / 1000.0);
    say(out, "         ref %+.2f deg  err %+.2f deg  rate %+.2f deg/s  I %+.4f  u %+.2f deg\r\n",
        static_cast<double>(s_bal.ref()) * r2d, static_cast<double>(s_bal.err()) * r2d,
        static_cast<double>(s_bal.rate()) * r2d, static_cast<double>(s_bal.integral()),
        static_cast<double>(s_bal.u()) * r2d);
    if (s_bal.aborted()) {
        say(out, "ABORT    %s at %.2f s: err %+.2f deg, u was %+.2f deg -> %s (%.2f s in, landing %.0f%%)\r\n",
            s_bal.state() == balance::State::kAbortImu ? "IMU fault" : "tip",
            static_cast<double>(s_bal_abort_ms) / 1000.0, static_cast<double>(s_bal.abortErr()) * r2d,
            static_cast<double>(s_bal.abortU()) * r2d, balance::abortPhase(s_bal),
            static_cast<double>(s_bal.abortSince()), static_cast<double>(s_bal.landFraction()) * 100.0);
    }
    say(out, "correction  %c ankle roll %+.2f deg = %+ld ticks   %c hip roll %+.2f deg = %+ld ticks   "
             "(envelope clamped %lu writes)\r\n",
        s_bal_side, static_cast<double>(s_bal.ankle()) * r2d, static_cast<long>(s_bal_dta),
        s_bal_side, static_cast<double>(s_bal.hip()) * r2d, static_cast<long>(s_bal_dth),
        static_cast<unsigned long>(s_bal_clamps));
}

// -- trim ------------------------------------------------------------------
// Status, gains and learned trims of the stance-hip trim (`pose ... S<L|R>[h]`).
void cmdTrim(Sink out, int argc, char** argv) {
    const double r2d = 57.29578;
    if (argc >= 2 && !strcmp(argv[1], "policy")) {
        // the stance trim on the policy's gait clock (ctrl_task.cpp g_ptrim; taken at the next arm)
        if (argc >= 3 && (!strcmp(argv[2], "on") || !strcmp(argv[2], "off"))) {
            const bool on = !strcmp(argv[2], "on");
            if (on) {
                robot::g_ptrim_kp.store(s_trim_cfg.kp);
                robot::g_ptrim_ki.store(s_trim_cfg.ki);
                robot::g_ptrim_tl.store(s_trim.learned('L'));
                robot::g_ptrim_tr.store(s_trim.learned('R'));
            }
            robot::g_ptrim_on.store(on);
            if (on) {
                say(out, "trim policy ON from the next arm: kp %.2f ki %.2f, T L %+.2f R %+.2f deg (copied now)\r\n",
                    static_cast<double>(s_trim_cfg.kp), static_cast<double>(s_trim_cfg.ki),
                    static_cast<double>(s_trim.learned('L')) * r2d, static_cast<double>(s_trim.learned('R')) * r2d);
            } else {
                out("trim policy OFF\r\n");
            }
            return;
        }
        say(out, "trim policy %s: state %s side %c hike %+.2f deg, T L %+.2f R %+.2f deg\r\n",
            robot::g_ptrim_on.load() ? "ON" : "OFF",
            balance::trimStateName(static_cast<balance::TrimState>(robot::g_ptrim_state.load())),
            robot::g_ptrim_side.load() ? robot::g_ptrim_side.load() : '-',
            static_cast<double>(robot::g_ptrim_hike.load()) * r2d, static_cast<double>(robot::g_ptrim_tl.load()) * r2d,
            static_cast<double>(robot::g_ptrim_tr.load()) * r2d);
        return;
    }
    if (argc >= 2 && !strcmp(argv[1], "off")) {
        if (s_trim.state() == balance::TrimState::kClosed || s_trim.state() == balance::TrimState::kHold) {
            s_trim.release();
            s_trim_ramp = false;
            s_trim_shown = s_trim.state();
            say(out, "trim FADE: hike %+.2f deg goes to 0 over %.1f s\r\n",
                static_cast<double>(s_trim.hike()) * r2d, static_cast<double>(s_trim_cfg.fade_s));
        } else {
            out("trim: no closed or held chain (fading / aborted chains fade on their own)\r\n");
        }
        return;
    }
    if (argc >= 2 && !strcmp(argv[1], "set")) {
        if (s_trim.engaged()) {
            out("trim set: refused while a chain is live -- `trim off` and wait for the fade\r\n");
            return;
        }
        balance::TrimConfig c;
        if (argc == 3 && !strcmp(argv[2], "default")) {
            s_trim_cfg = c;
            out("trim: gains back to the defaults\r\n");
            return;
        }
        if (argc < 4) {
            out("usage: trim set <kp> <ki> [lim_deg] [tlim_deg] [fade_s] [abort_deg] [learn_deg] [keep_deg] | default\r\n");
            return;
        }
        c.kp = strtof(argv[2], nullptr);
        c.ki = strtof(argv[3], nullptr);
        if (argc >= 5) c.lim_rad = strtof(argv[4], nullptr) / 57.29578f;
        if (argc >= 6) c.t_lim_rad = strtof(argv[5], nullptr) / 57.29578f;
        if (argc >= 7) c.fade_s = strtof(argv[6], nullptr);
        if (argc >= 8) c.abort_rad = strtof(argv[7], nullptr) / 57.29578f;
        if (argc >= 9) c.learn_rad = strtof(argv[8], nullptr) / 57.29578f;
        if (argc >= 10) c.keep_rad = strtof(argv[9], nullptr) / 57.29578f;
        const char* bad = balance::validateTrim(c);
        if (bad) {
            say(out, "trim set: refused (%s)\r\n", bad);
            return;
        }
        s_trim_cfg = c;
        s_trim.configure(c);
        out("trim: gains set\r\n");
        return;
    }
    if (argc >= 2 && !strcmp(argv[1], "T")) {
        if (argc == 3 && !strcmp(argv[2], "clear")) {
            s_trim.clearLearned();
            out("trim: learned T cleared (L 0, R 0)\r\n");
            return;
        }
        if (argc != 4 || (argv[2][0] != 'L' && argv[2][0] != 'R') || argv[2][1] != 0) {
            out("usage: trim T <L|R> <deg> | trim T clear   (deg: the stepper's hike convention, + lifts the other hip)\r\n");
            return;
        }
        s_trim.configure(s_trim_cfg);
        if (!s_trim.setLearned(argv[2][0], strtof(argv[3], nullptr) / 57.29578f)) {
            out("trim T: not a number\r\n");
            return;
        }
        say(out, "trim: T %c = %+.2f deg (clipped to +-%.1f)\r\n", argv[2][0],
            static_cast<double>(s_trim.learned(argv[2][0])) * r2d, static_cast<double>(s_trim_cfg.t_lim_rad) * r2d);
        return;
    }
    if (argc >= 2) {
        out("usage: trim [off | set <kp> <ki> [lim_deg] [tlim_deg] [fade_s] [abort_deg] [learn_deg] [keep_deg] | "
            "set default | "
            "T <L|R> <deg> | T clear]   (T in deg, the stepper's hike convention: + lifts the other hip, "
            "same sign on both sides)\r\n");
        return;
    }
    if (s_trim_abort_latched) {
        say(out, "ABORTED since the last read: %c stance, %s, err %+.2f deg\r\n", s_trim_abort_side,
            s_trim_abort_imu ? "IMU" : "tip", static_cast<double>(s_trim_abort_err) * r2d);
        s_trim_abort_latched = false;
    } else {
        out("aborts   none since the last read\r\n");
    }
    say(out, "gains    kp %.3f  ki %.3f /s  lim %.1f deg  tlim %.1f deg  fade %.2f s  abort %.1f deg\r\n",
        static_cast<double>(s_trim_cfg.kp), static_cast<double>(s_trim_cfg.ki),
        static_cast<double>(s_trim_cfg.lim_rad) * r2d, static_cast<double>(s_trim_cfg.t_lim_rad) * r2d,
        static_cast<double>(s_trim_cfg.fade_s), static_cast<double>(s_trim_cfg.abort_rad) * r2d);
    say(out, "learned  T L %+.2f deg  T R %+.2f deg  (hike convention: + lifts the other hip)\r\n",
        static_cast<double>(s_trim.learned('L')) * r2d, static_cast<double>(s_trim.learned('R')) * r2d);
    say(out, "learning |e| <= %.1f deg; past %.1f deg, an abort or a clamped hike puts T back: last %s\r\n",
        static_cast<double>(s_trim_cfg.learn_rad) * r2d, static_cast<double>(s_trim_cfg.keep_rad) * r2d,
        s_trim.lastReverted() ? "PUT BACK" : "kept");
    float roll = 0.0f;
    if (balReadRoll(&roll)) {
        say(out, "roll now %+.2f deg  (+ = leaning to the robot's RIGHT)\r\n", static_cast<double>(roll) * r2d);
    } else {
        out("roll now unavailable: no fresh IMU attitude (`imu`)\r\n");
    }
    if (!s_trim.engaged()) {
        out("state    off (start a chain with `pose ... S<L|R>`)\r\n");
    } else {
        say(out, "state    %s, %c stance\r\n", balance::trimStateName(s_trim.state()), s_trim.side());
        say(out, "         ref %+.2f deg  err %+.2f deg  hike %+.2f deg  -> %c hip roll %+.2f deg = %+ld ticks\r\n",
            static_cast<double>(s_trim.ref()) * r2d, static_cast<double>(s_trim.err()) * r2d,
            static_cast<double>(s_trim.hike()) * r2d, s_trim.side(),
            static_cast<double>(s_trim.hipJoint()) * r2d, static_cast<long>(s_trim_dth));
        if (s_trim.aborted()) {
            say(out, "ABORT    err %+.2f deg at the abort, fading (%.0f%% left)\r\n",
                static_cast<double>(s_trim.abortErr()) * r2d, static_cast<double>(s_trim.fadeLeft()) * 100.0);
        }
    }
    if (s_tres_bh >= 0) {
        say(out, "residual %s %+ld ticks, fading\r\n", obs::kBusJointNames[s_tres_bh], static_cast<long>(s_tres_dt));
    }
    say(out, "envelope clamped %lu writes\r\n", static_cast<unsigned long>(s_trim_clamps));
}

}  // namespace

static void traceTick(scsbus::Bus* bus, TickType_t now) {
    if (!s_trace_on) return;
    if (now >= s_trace_until || s_trace_n >= kTraceMax) { s_trace_on = false; return; }
    scsbus::Feedback f{};
    if (bus->readFeedback(s_trace_id, f) != scsbus::Status::kOk) return;
    s_trace_ms[s_trace_n] = static_cast<uint16_t>(pdTICKS_TO_MS(now - s_traj_t0));
    s_trace_pos[s_trace_n] = static_cast<int16_t>(f.position);
    s_trace_spd[s_trace_n] = static_cast<int16_t>(f.speed);
    s_trace_load[s_trace_n] = static_cast<int16_t>(f.load);
    ++s_trace_n;
}

void traceDump(Sink out) {
    say(out, "trace id %u: %d samples (ms pos spd load)\r\n",
        static_cast<unsigned>(s_trace_id), s_trace_n);
    for (int k = 0; k < s_trace_n; ++k) {
        say(out, "T %u %d %d %d\r\n", static_cast<unsigned>(s_trace_ms[k]),
            static_cast<int>(s_trace_pos[k]), static_cast<int>(s_trace_spd[k]),
            static_cast<int>(s_trace_load[k]));
    }
    out("trace end\r\n");
}

void fallTick(Sink out) { fallTickImpl(out); }
void servoRamTick(Sink out) { servoRamTickImpl(out); }
void benchVbatTick() { benchVbatTickImpl(); }
void flailTick(Sink out) { flailTickImpl(out); }
#if BIMO_POWER_LITE
void railTick(Sink out) { railTickImpl(out); }
#endif

// `track ...` -- the on-board gait track (see the s_track block). Frames are 42 hex digits each
// (gaitplay/track.h: ddd ms after the previous frame, pp phase, f flags, 12 x qqq goal ticks in
// gaitplay::kLegJoints order), up to 4 per `track add` line; replies are one short line so the host can
// stream them. `track play [lead_ms] [notrim]` needs >= 2 frames, all 12 leg servos fitted and torque on,
// and (with the trim) a fresh attitude.
// The Track lives on the heap, allocated once at the first `track` command: an image that never plays a
// track pays nothing for it. false (and says so) when the heap cannot hold it.
static bool trackAlloc(Sink out) {
    if (s_trk != nullptr) return true;
    void* m = heap_caps_malloc(sizeof(gaitplay::Track), MALLOC_CAP_8BIT);
    if (m == nullptr) {
        say(out, "track: no memory for the %u-byte queue (%u bytes free in the largest block)\r\n",
            static_cast<unsigned>(sizeof(gaitplay::Track)),
            static_cast<unsigned>(heap_caps_get_largest_free_block(MALLOC_CAP_8BIT)));
        return false;
    }
    s_trk = new (m) gaitplay::Track();
    return true;
}

// `liftgate [set <lvl_deg> <rate_deg_s> <dwell_ms> <timeout_ms> | on | off]` -- the lift gate (see s_gate above).
// The thresholds and on / off live in RAM until reboot, like `trim`; they apply to the next gate frame.
void cmdLiftgate(Sink out, int argc, char** argv) {
    const double r2d = 57.29578;
    const char* sub = argc >= 2 ? argv[1] : "";
    gaitplay::LiftGateConfig c = s_gate.config();
    if (!strcmp(sub, "on") || !strcmp(sub, "off")) {
        c.enabled = !strcmp(sub, "on");
        s_gate.configure(c);
        say(out, "liftgate %s (frames flagged kGate are %s)\r\n", c.enabled ? "ON" : "OFF",
            c.enabled ? "checked" : "ignored; the track plays as without a gate");
        return;
    }
    if (!strcmp(sub, "set")) {
        if (argc != 6 || !isNumber(argv[2]) || !isNumber(argv[3]) || !isNumber(argv[4]) || !isNumber(argv[5])) {
            out("usage: liftgate set <lvl_deg> <rate_deg_s> <dwell_ms> <timeout_ms>\r\n");
            return;
        }
        c.lvl_rad = strtof(argv[2], nullptr) / 57.29578f;
        c.rate_rad_s = strtof(argv[3], nullptr) / 57.29578f;
        const long dw = num(argv[4], -1), to = num(argv[5], -1);
        if (dw < 0 || to < 0) { out("liftgate set: dwell and timeout are ms >= 0\r\n"); return; }
        c.dwell_ms = static_cast<uint32_t>(dw);
        c.timeout_ms = static_cast<uint32_t>(to);
        const char* bad = gaitplay::validateGate(c);
        if (bad) { say(out, "liftgate set: refused (%s)\r\n", bad); return; }
        s_gate.configure(c);
        say(out, "liftgate: lvl %.1f deg, rate %.0f deg/s, dwell %lu ms, timeout %lu ms\r\n", static_cast<double>(c.lvl_rad * 57.29578f),
            static_cast<double>(c.rate_rad_s * 57.29578f), static_cast<unsigned long>(c.dwell_ms), static_cast<unsigned long>(c.timeout_ms));
        return;
    }
    if (sub[0] != 0) { out("usage: liftgate [set <lvl_deg> <rate_deg_s> <dwell_ms> <timeout_ms> | on | off]\r\n"); return; }
    const gaitplay::GateStats& st = s_gate.stats();
    say(out, "liftgate %s: lvl %.1f deg, rate %.0f deg/s, dwell %lu ms, timeout %lu ms; roll_ds L %+.2f R %+.2f deg%s\r\n",
        c.enabled ? "ON" : "OFF", static_cast<double>(c.lvl_rad * 57.29578f), static_cast<double>(c.rate_rad_s * 57.29578f),
        static_cast<unsigned long>(c.dwell_ms), static_cast<unsigned long>(c.timeout_ms),
        static_cast<double>(s_gate.ref('L') * r2d), static_cast<double>(s_gate.ref('R') * r2d),
        s_gate.holding() ? "; HOLDING (clock parked)" : "");
    say(out, "liftgate gates %lu holds %lu held %lu ms timeouts %lu (since the last `track play`)%s\r\n",
        static_cast<unsigned long>(st.gates), static_cast<unsigned long>(st.holds), static_cast<unsigned long>(st.held_ms),
        static_cast<unsigned long>(st.timeouts), s_gate_timed_out ? "; the last track ENDED at a gate timeout" : "");
}

void cmdTrack(Sink out, int argc, char** argv) {
    const char* sub = argc >= 2 ? argv[1] : "";
    if (!trackAlloc(out)) return;
    if (!strcmp(sub, "add")) {
        if (argc < 3 || argc > 6) { out("usage: track add <frame> [<frame> ... up to 4] (42 hex digits each)\r\n"); return; }
        if (s_trk->state() == gaitplay::State::kDone || s_trk->state() == gaitplay::State::kResting) {
            out("track add: the track has ended -- `track clear` first\r\n");
            return;
        }
        int added = 0;
        for (int k = 2; k < argc; ++k) {
            gaitplay::Frame f;
            if (!gaitplay::parseFrame(argv[k], s_track_prev_t, &f)) {
                say(out, "track add: frame %d malformed (42 hex digits) -- %d queued before it\r\n", k - 1, added);
                return;
            }
            if (!s_trk->add(f)) {
                say(out, "track add: frame %d refused (%s) -- %d queued before it\r\n", k - 1,
                    s_trk->queued() >= gaitplay::kCap ? "queue full" :
                    (s_trk->state() == gaitplay::State::kStopping ? "stopping" : "not after the last frame"), added);
                return;
            }
            if (!(f.flags & gaitplay::kRest)) s_track_prev_t = f.t_ms;
            ++added;
        }
        say(out, "track +%d q %d t %lu\r\n", added, s_trk->queued(), static_cast<unsigned long>(s_trk->lastTime()));
        return;
    }
    if (!strcmp(sub, "clear")) {
        if (s_track_on) { out("track clear: playing -- `track stop` or `track halt` first\r\n"); return; }
        s_trk->clear();
        s_track_prev_t = 0;
        s_track_shown = gaitplay::State::kIdle;
        out("track cleared\r\n");
        return;
    }
    if (!strcmp(sub, "stop")) {
        if (!s_track_on) { out("track stop: not playing\r\n"); return; }
        if (s_gate.holding()) {
            // parked at a gate frame, both feet down: the step end the stop would wait for is a lift-off away
            s_gate.abandon();
            s_trk->abortToRest(s_track_t);
            say(out, "track: stopped in the lift gate's hold at %lu ms, both feet down, then the rest pose\r\n",
                static_cast<unsigned long>(s_track_t));
            return;
        }
        s_trk->stop();
        say(out, "track: stopping at the next step end (now %lu ms), then the rest pose\r\n",
            static_cast<unsigned long>(s_track_t));
        return;
    }
    if (!strcmp(sub, "halt")) {
        if (!s_track_on) { out("track halt: not playing\r\n"); return; }
        // freeze: the stream holds this tick's nominal targets; a live trim fades on its own hip
        memcpy(s_traj_start, s_traj_nom, sizeof s_traj_start);
        memcpy(s_traj_tgt, s_traj_nom, sizeof s_traj_tgt);
        s_traj_ms = 200;
        s_traj_zv_ms = 0;
        s_traj_t0 = xTaskGetTickCount();
        s_track_on = false;
        s_gate.abandon();
        if (s_trim.state() == balance::TrimState::kClosed || s_trim.state() == balance::TrimState::kHold) s_trim.release();
        s_track_drv.reset();
        const uint32_t steps = s_trk->steps();
        s_trk->clear();
        s_track_prev_t = 0;
        s_track_shown = gaitplay::State::kIdle;
        say(out, "track HALTED at %lu ms (%lu step ends): the targets hold here, the trim fades over %.1f s; "
            "the queue is cleared\r\n", static_cast<unsigned long>(s_track_t), static_cast<unsigned long>(steps),
            static_cast<double>(s_trim_cfg.fade_s));
        return;
    }
    if (!strcmp(sub, "rest")) {
        if (argc < 3) { out("usage: track rest <ms 200-5000>\r\n"); return; }
        s_trk->setRestMs(static_cast<uint32_t>(num(argv[2], 1000)));
        say(out, "track rest move %lu ms\r\n", static_cast<unsigned long>(s_trk->restMs()));
        return;
    }
    if (!strcmp(sub, "steps")) {
        // The whole reply is formatted first and handed to the sink ONCE: one
        // take of the Wi-Fi CLI's lock instead of 17, each of which could wait
        // behind the wcli task's sends (#297). Same text as before.
        static char buf[kTrackStepLog * 96 + 96];   // housekeeping only
        size_t used = 0;
        const uint32_t n = s_track_nsteps < kTrackStepLog ? s_track_nsteps : kTrackStepLog;
        auto put = [&](int w) {   // snprintf's count -> bytes actually in buf (a truncation stops there)
            if (w <= 0) return;
            const size_t room = sizeof buf - used;   // the terminator's byte included
            used += static_cast<size_t>(w) < room ? static_cast<size_t>(w) : room - 1;
        };
        put(snprintf(buf, sizeof buf, "track steps: the last %lu of %lu single supports (deg)\r\n",
                     static_cast<unsigned long>(n), static_cast<unsigned long>(s_track_nsteps)));
        for (uint32_t k = s_track_nsteps - n; k < s_track_nsteps; ++k) {
            const balance::StepReport& r = s_track_log[k % kTrackStepLog];
            char gbuf[16];
            put(snprintf(buf + used, sizeof buf - used,
                "TS %lu %c in %.1f out %.1f e %+.1f T %+.1f hike %+.1f %s%s%s\r\n", static_cast<unsigned long>(k + 1),
                r.stance, static_cast<double>(r.lean_in * 57.29578f), static_cast<double>(r.lean_out * 57.29578f),
                static_cast<double>(r.e_mid * 57.29578f), static_cast<double>(r.t_mid * 57.29578f),
                static_cast<double>(r.hike_mid * 57.29578f), r.aborted ? "ABORT" : "ok", r.reverted ? " Tback" : "",
                gSuffix(gbuf, sizeof gbuf, s_track_g[k % kTrackStepLog])));
        }
        out(buf);
        return;
    }
    if (!strcmp(sub, "play")) {
        if (fallLocked(out)) return;
        scsbus::Bus* bus = claimBus(out);
        if (!bus) return;
        if (balLanding(out)) return;
        if (s_track_on) { out("track play: already playing\r\n"); return; }
        if (s_trk->state() != gaitplay::State::kIdle) { out("track play: the track has ended -- `track clear` and add frames\r\n"); return; }
        if (s_trk->queued() < 2) { say(out, "track play: %d frame(s) queued, need >= 2\r\n", s_trk->queued()); return; }
        long lead = 1500;
        bool trim = true;
        for (int k = 2; k < argc; ++k) {
            if (!strcmp(argv[k], "notrim")) trim = false;
            else if (isNumber(argv[k])) lead = num(argv[k], 1500);
            else { say(out, "track play: unknown token '%s'\r\n", argv[k]); return; }
        }
        if (lead < 300 || lead > 10000) { out("track play: lead-in must be 300-10000 ms\r\n"); return; }
        const obs::Calibration& cal = robot::calibration();
        int32_t tgt[obs::kNumBusJoints] = {};
        bool on[obs::kNumBusJoints] = {};
        const gaitplay::Frame* f0 = s_trk->peek(0);
        for (int j = 0; j < gaitplay::kJoints; ++j) {
            const int b = obs::busIndexOfName(gaitplay::kLegJoints[j]);
            if (b < 0 || !cal.fitted[b]) {
                say(out, "track play: %s is not fitted in `cal` -- a track needs all 12 leg joints\r\n", gaitplay::kLegJoints[j]);
                return;
            }
            s_track_bus[j] = b;
            on[b] = true;
            tgt[b] = clampToJointRange(obs::kBusServoId[b], f0->q[j], out);
        }
        for (int b = 0; b < obs::kNumBusJoints; ++b) {
            if (on[b] && !torqueGate(bus, out, obs::kBusServoId[b])) return;
        }
        if (trim) {
            const char* bad = balance::validateTrim(s_trim_cfg);
            if (bad) { say(out, "track play: trim gains refused (%s) -- fix with `trim set`\r\n", bad); return; }
            float r = 0.0f;
            if (!balReadRoll(&r)) { out("track play: no fresh IMU attitude (`imu` to check; `notrim` plays open loop) -- not moving\r\n"); return; }
        }
        balStop(out, "track");
        trimStop(out, "track");
        if (!startSmooth(bus, tgt, on, lead, out, "track")) return;
        if (!s_trk->start()) { s_traj_active = false; out("track play: the track did not start\r\n"); return; }
        s_track_on = true;
        s_track_trim = trim;
        s_track_lead_ms = lead;
        s_track_t = s_trk->startTime();
        s_track_clamps = 0;
        s_track_dry_said = false;
        s_track_shown = gaitplay::State::kPlaying;
        s_track_nsteps = 0;
        s_track_drv.reset();
        s_gate.begin();
        s_gate_g = s_gate_chain = -1;
        s_gate_timed_out = false;
        s_trim.configure(s_trim_cfg);
        s_trim_last = xTaskGetTickCount();
        s_trim_clamps = 0;
        s_trim_shown = s_trim.state();
        say(out, "track PLAY: %ld ms to the first frame, then %d frames (%.1f s queued); trim %s, T L %+.2f R %+.2f deg\r\n",
            lead, s_trk->queued(), static_cast<double>(s_trk->lastTime() - s_trk->startTime()) / 1000.0,
            trim ? "ON" : "OFF (open loop)", static_cast<double>(s_trim.learned('L') * 57.29578f),
            static_cast<double>(s_trim.learned('R') * 57.29578f));
        return;
    }
    if (sub[0] != 0) { out("usage: track [add <frames>|play [lead_ms] [notrim]|stop|halt|clear|rest <ms>|steps]\r\n"); return; }
    static const char* const kStates[] = {"idle", "playing", "stopping", "resting", "done"};
    const int si = static_cast<int>(s_trk->state());
    say(out, "track %s%s: queued %d/%d to t %lu ms, play t %lu ms, %lu step ends, %lu single supports reported\r\n",
        kStates[si < 5 ? si : 0], (s_track_on && !s_traj_active) ? " (stream stopped)" : "", s_trk->queued(),
        gaitplay::kCap, static_cast<unsigned long>(s_trk->lastTime()), static_cast<unsigned long>(s_track_t),
        static_cast<unsigned long>(s_trk->steps()), static_cast<unsigned long>(s_track_nsteps));
    say(out, "track trim %s, lead-in %ld ms, rest move %lu ms, envelope clamped %lu writes%s\r\n",
        s_track_trim ? "ON" : "OFF", s_track_lead_ms, static_cast<unsigned long>(s_trk->restMs()),
        static_cast<unsigned long>(s_track_clamps), s_track_dry_said ? ", queue DRY (holding)" : "");
    if (s_gate.holding() || s_gate.stats().gates > 0 || s_gate_timed_out) {
        say(out, "track gate: %lu gate frames, %lu holds, %lu ms held, %lu timeouts%s%s\r\n",
            static_cast<unsigned long>(s_gate.stats().gates), static_cast<unsigned long>(s_gate.stats().holds),
            static_cast<unsigned long>(s_gate.stats().held_ms), static_cast<unsigned long>(s_gate.stats().timeouts),
            s_gate.holding() ? ", HOLDING (clock parked)" : "", s_gate_timed_out ? ", end reason GATE-TIMEOUT" : "");
    }
    if (s_track_nsteps > 0) {
        // the last TS line again: the Wi-Fi host polls this reply (async lines never reach it), so its stop
        // rule sees every single support
        const balance::StepReport& r = s_track_log[(s_track_nsteps - 1) % kTrackStepLog];
        char gbuf[16];
        say(out, "TS %lu %c in %.1f out %.1f e %+.1f T %+.1f hike %+.1f %s%s%s\r\n", static_cast<unsigned long>(s_track_nsteps),
            r.stance, static_cast<double>(r.lean_in * 57.29578f), static_cast<double>(r.lean_out * 57.29578f),
            static_cast<double>(r.e_mid * 57.29578f), static_cast<double>(r.t_mid * 57.29578f),
            static_cast<double>(r.hike_mid * 57.29578f), r.aborted ? "ABORT" : "ok", r.reverted ? " Tback" : "",
            gSuffix(gbuf, sizeof gbuf, s_track_g[(s_track_nsteps - 1) % kTrackStepLog]));
    }
    if (s_gate_timed_out) {
        // the Wi-Fi host polls this reply: the timeout it must stop on (a stop, not a fall)
        say(out, "TS %lu %c GATE-TIMEOUT held %lu ms dev %+.1f rate %+.1f\r\n", static_cast<unsigned long>(s_gate_to_n + 1),
            s_gate_to_side, static_cast<unsigned long>(s_gate_to_held), static_cast<double>(s_gate_to_dev),
            static_cast<double>(s_gate_to_rate));
    }
}

constexpr int kSwRH = obs::busIndexOfName("R_hip_roll"), kSwLH = obs::busIndexOfName("L_hip_roll"),
              kSwRA = obs::busIndexOfName("R_ankle_roll"), kSwLA = obs::busIndexOfName("L_ankle_roll");

// `sweep [amp_ticks] [f1 f2 ...]` -- system identification: with both feet down and the last pose
// held, add amp*sin(2 pi f t) (same ticks on all four roll joints = lateral pelvis shift) at each
// frequency in turn (default 0.5 1 1.5 2 2.5 3 4 Hz, >= 4 cycles / 3 s each, 0.4 s cosine tapers).
// Stops by itself if the roll moves > 6 deg from the start; any new pose/move/home ends it; the
// fall guard stays on. The flight recorder carries goal/present/IMU for the frequency response.
void cmdSweep(Sink out, int argc, char** argv) {
    if (fallLocked(out)) return;
    scsbus::Bus* bus = claimBus(out);
    if (!bus) return;
    if (argc >= 2 && !strcmp(argv[1], "stop")) { s_sw.on = false; out("sweep stopped\r\n"); return; }
    if (s_bal.engaged()) { out("sweep: single-stance balance is engaged -- double support only\r\n"); return; }
    if (s_track_on) { out("sweep: a gait track is playing\r\n"); return; }
    bool any = false;
    for (int b = 0; b < obs::kNumBusJoints; ++b) any = any || s_traj_on[b];
    if (!any || !s_traj_on[kSwRH] || !s_traj_on[kSwLH] || !s_traj_on[kSwRA] || !s_traj_on[kSwLA]) {
        out("sweep: send a full-body pose first (the sweep rides on the held pose)\r\n");
        return;
    }
    long amp = argc >= 2 ? num(argv[1], 11) : 11;
    if (amp < 1) amp = 1;
    if (amp > 34) amp = 34;                 // <= 3 deg
    RollSweep sw;
    sw.amp = static_cast<int32_t>(amp);
    for (int k = 2; k < argc && sw.nf < 12; ++k) {
        const float f = strtof(argv[k], nullptr);
        if (f >= 0.1f && f <= 8.0f) sw.f[sw.nf++] = f;
    }
    if (sw.nf == 0) {
        const float d[] = {0.5f, 1.0f, 1.5f, 2.0f, 2.5f, 3.0f, 4.0f};
        for (float f : d) sw.f[sw.nf++] = f;
    }
    if (!balReadRoll(&sw.roll0)) { out("sweep: no fresh IMU attitude -- not moving\r\n"); return; }
    if (!s_traj_active) {                   // re-open the stream holding the last targets
        int32_t tgt[obs::kNumBusJoints];
        memcpy(tgt, s_traj_tgt, sizeof tgt);
        bool on[obs::kNumBusJoints];
        memcpy(on, s_traj_on, sizeof on);
        if (!startSmooth(bus, tgt, on, 300, out, "sweep")) return;
    }
    float total = 0.0f;
    for (int k = 0; k < sw.nf; ++k) total += fmaxf(3.0f, 4.0f / sw.f[k]) + 0.8f;
    sw.t0 = xTaskGetTickCount();
    sw.on = true;
    s_sw = sw;
    say(out, "sweep: +-%ld ticks (+-%.1f deg) on both hip+ankle rolls, %d freqs, %.0f s, stops if roll moves > 6 deg\r\n",
        amp, static_cast<double>(amp) * 0.0879, sw.nf, static_cast<double>(total));
}

void poseTick(Sink out) {
    // the IMU's online bias may follow the gyro only while nothing commands motion
    robot::g_imu_bias_allow.store(robot::g_imu_bias_online.load() && !s_traj_active && !s_track_on &&
                                  !robot::g_ctrl_owns_bus.load() &&
                                  robot::g_mode_request.load() != robot::Mode::kRun);
    if (!s_traj_active) {
        // trace tail after the stream: keep sampling until s_trace_until
        if (s_trace_on) {
            const TickType_t now = xTaskGetTickCount();
            if (now - s_traj_last >= pdMS_TO_TICKS(20)) {
                s_traj_last = now;
                scsbus::Bus* bus = claimBus(out);
                if (bus) traceTick(bus, now);
            }
        }
        return;
    }
    if (robot::g_ctrl_owns_bus.load() ||
        robot::g_mode_request.load() == robot::Mode::kRun) {
        s_traj_active = false;
        balStop(out, "the loop was armed");
        trimStop(out, "the loop was armed");
        out("smooth pose cancelled -- the loop was armed\r\n");
        return;
    }
    const TickType_t now = xTaskGetTickCount();
    if (now - s_traj_last < pdMS_TO_TICKS(20)) return;     // ~50 Hz evaluation
    s_traj_last = now;
    const int64_t rec_t0 = esp_timer_get_time();
    scsbus::Bus* bus = claimBus(out);
    if (!bus) { s_traj_active = false; balStop(out, "no bus"); trimStop(out, "no bus"); return; }
    const long el = static_cast<long>(pdTICKS_TO_MS(now - s_traj_t0));
    // quintic minimum-jerk: s = 10t^3 - 15t^4 + 6t^5, optionally ZV-shaped
    auto quintic = [](float t) {
        if (t <= 0.0f) return 0.0f;
        if (t >= 1.0f) return 1.0f;
        const float t2 = t * t, t3 = t2 * t, t4 = t3 * t, t5 = t4 * t;
        return 10.0f * t3 - 15.0f * t4 + 6.0f * t5;
    };
    const long total_ms = s_traj_ms + s_traj_zv_ms;
    float tau = static_cast<float>(el) / static_cast<float>(total_ms);
    if (tau > 1.0f) tau = 1.0f;
    float sc;
    if (s_traj_zv_ms > 0) {
        const float a = static_cast<float>(el) / static_cast<float>(s_traj_ms);
        const float b = static_cast<float>(el - s_traj_zv_ms) / static_cast<float>(s_traj_ms);
        sc = 0.5f * quintic(a) + 0.5f * quintic(b);
    } else {
        sc = quintic(static_cast<float>(el) / static_cast<float>(s_traj_ms));
    }
    // Write rule (Tom 2026-09-03, "make sure we don't have single ticks that
    // are too close together in time"): a joint gets a new goal when it has
    // >= kBigStep ticks to move, or >= 1 tick AND >= kMinIntervalMs since its
    // last write, or at the very end. Its speed is the distance over the
    // interval it will take -- the servo GLIDES between updates instead of
    // being poked one tick every 20 ms against its dead zone.
    balTick(now, out);
    // a playing track: past its lead-in (the min-jerk move to the first frame) the track sets the targets
    const bool track_live = s_track_on && el >= s_track_lead_ms;
    if (track_live) trackTick(now, el, out);
    else trimTick(now, sc, out);
    if (tau >= 1.0f) s_trim_ramp = false;      // the chain's first move is over: T fully applied
    // `sweep`: this tick's offset (ticks) and its roll guard
    float sw_off = 0.0f;
    if (s_sw.on) {
        const float t = static_cast<float>(pdTICKS_TO_MS(now - s_sw.t0)) / 1000.0f;
        float ts = 0.0f;
        int k = 0;
        for (; k < s_sw.nf; ++k) {
            const float dur = fmaxf(3.0f, 4.0f / s_sw.f[k]) + 0.8f;    // >= 4 cycles, + 0.4 s tapers
            if (t < ts + dur) {
                const float u = t - ts;
                const float env = fminf(1.0f, fminf(u, dur - u) / 0.4f);
                const float e = 0.5f - 0.5f * cosf(3.14159265f * fmaxf(0.0f, env));
                sw_off = static_cast<float>(s_sw.amp) * e * sinf(6.2831853f * s_sw.f[k] * u);
                break;
            }
            ts += dur;
        }
        float r = 0.0f;
        if (k >= s_sw.nf) {
            s_sw.on = false;
            out("sweep done\r\n");
        } else if (balReadRoll(&r) && fabsf(r - s_sw.roll0) > 6.0f / 57.29578f) {
            s_sw.on = false;
            sw_off = 0.0f;
            say(out, "sweep STOPPED at %.1f Hz: roll %+.1f deg moved > 6 deg from the start\r\n",
                static_cast<double>(s_sw.f[k]), static_cast<double>(r * 57.29578f));
        }
    }
    const int32_t kBigStep = s_traj_bigstep;
    const long kMinIntervalMs = s_traj_minint_ms;
    uint8_t ids[obs::kNumBusJoints];
    int32_t steps[obs::kNumBusJoints];
    uint16_t spds[obs::kNumBusJoints];
    int n = 0;
    bool changed = false;
    memset(s_rec_written, 0, sizeof s_rec_written);
    for (int b = 0; b < obs::kNumBusJoints; ++b) {
        if (!s_traj_on[b]) continue;
        const float d = static_cast<float>(s_traj_tgt[b] - s_traj_start[b]);
        int32_t want = tau >= 1.0f
            ? s_traj_tgt[b]
            : s_traj_start[b] + static_cast<int32_t>(lroundf(sc * d));
        if (track_live) want = s_track_want[b];
        s_traj_nom[b] = want;
        if (s_bal.aborted()) {
            // ABORT: the nominal target at the abort tick is where the landing
            // starts; from there every joint returns to where this stream began
            // (the double-support pre-lift pose). No attitude is consulted.
            if (!s_bal_from_set[b]) {
                s_bal_from[b] = want;
                s_bal_from_set[b] = true;
            }
            want = balance::landTarget(s_bal_from[b], s_bal_home[b], s_bal.landFraction());
        }
        if (s_sw.on && (b == kSwRH || b == kSwLH || b == kSwRA || b == kSwLA)) {
            bool hit = false;
            want = clampTicks(obs::kBusServoId[b], want + static_cast<int32_t>(lroundf(sw_off)), &hit);
        }
        if ((s_trim.engaged() && b == s_trim_bh) || b == s_tres_bh) {
            // the stance trim (and a previous chain's fading residual) rides on the nominal target,
            // inside the calibrated envelope like every other bench write
            bool hit = false;
            const int32_t dtrim = (s_trim.engaged() && b == s_trim_bh ? s_trim_dth : 0) + (b == s_tres_bh ? s_tres_dt : 0);
            want = clampTicks(obs::kBusServoId[b], want + dtrim, &hit);
            if (hit) ++s_trim_clamps;
        }
        if (s_bal.engaged() && (b == s_bal_ba || b == s_bal_bh)) {
            // the balance correction rides on the nominal target, inside the
            // calibrated envelope like every other bench write
            bool hit = false;
            want = clampTicks(obs::kBusServoId[b],
                              want + (b == s_bal_ba ? s_bal_dta : s_bal_dth), &hit);
            if (hit) ++s_bal_clamps;
        }
        const int32_t dstep = want - s_traj_sent[b];
        const int32_t mag = dstep < 0 ? -dstep : dstep;
        const long since_ms = static_cast<long>(pdTICKS_TO_MS(now - s_traj_tsent[b]));
        const bool go = (mag >= kBigStep) ||
                        (mag >= 1 && since_ms >= kMinIntervalMs) ||
                        (tau >= 1.0f && mag >= 1);
        ids[n] = obs::kBusServoId[b];
        if (!go) {
            steps[n] = s_traj_sent[b];
            spds[n] = s_traj_spd[b];
            ++n;
            continue;
        }
        changed = true;
        // CLOSED-LOOP speed (2026-09-03, knee trace): the speed that closes
        // the gap from the servo's MEASURED position to this sub-target within
        // one tick. Open-loop "profile speed x 0.9" let lag accumulate to ~10 %
        // of the move, which the servo then crept off at the floor speed for
        // a second after the profile ended -- the wobbly finish.
        int32_t actual = s_traj_sent[b];
        bus->readPosition(obs::kBusServoId[b], actual);
        const int32_t gap = want - actual;
        const int32_t gapmag = gap < 0 ? -gap : gap;
        const long dt_ms = since_ms < 20 ? 20 : since_ms;
        float v = static_cast<float>(gapmag) * 1000.0f / static_cast<float>(dt_ms) *
                  s_traj_headroom;
        if (v < s_traj_floor) v = s_traj_floor;
        if (v > 3400.0f) v = 3400.0f;
        steps[n] = want;
        spds[n] = static_cast<uint16_t>(v);
        s_traj_sent[b] = want;
        s_traj_spd[b] = spds[n];
        s_traj_tsent[b] = now;
        s_rec_written[b] = true;
        ++n;
    }
    if (changed && n > 0) {
        bus->syncWritePositions(ids, steps, spds, static_cast<size_t>(n),
                                s_traj_acc);
    }
    traceTick(bus, now);
    // The recorder reads the servos AFTER the write (cli::recorderTick), so
    // it never sits between the attitude read and the goals going out.
    s_rec_ticked = true;
    s_rec_t0 = rec_t0;
    s_rec_work_us = static_cast<uint32_t>(esp_timer_get_time() - rec_t0);
    s_rec_wrote = changed && n > 0;
    if (tau >= 1.0f) {
        if (s_bal.armed()) {
            // the lift is done: the reference is the roll the robot settled at, the PI starts from zero
            s_bal.start(s_bal_roll);
            s_bal_shown = s_bal.state();
            say(out, "balance: move done, PI starts, ref roll %+.2f deg\r\n",
                static_cast<double>(s_bal_roll * 57.29578f));
        }
        if (s_track_on) {
            // the track streams until it is done (rested) and the last step's fade is over
            if (s_trk->state() == gaitplay::State::kDone && !trimLive()) {
                s_track_on = false;
                memcpy(s_traj_tgt, s_traj_nom, sizeof s_traj_tgt);     // a later sweep/stream holds these
                s_traj_active = false;
                say(out, "track done at %lu ms: %lu step ends, %lu single supports reported, standing at the "
                    "rest pose; trim T L %+.2f R %+.2f deg\r\n", static_cast<unsigned long>(s_track_t),
                    static_cast<unsigned long>(s_trk->steps()), static_cast<unsigned long>(s_track_nsteps),
                    static_cast<double>(s_trim.learned('L') * 57.29578f),
                    static_cast<double>(s_trim.learned('R') * 57.29578f));
            }
        } else if (trimLive()) {
            // the move is over, the trim is not (closed, held or fading): keep ticking
        } else if (s_bal.engaged()) {
            // the stream is over, the hold is not: keep ticking so the
            // feedback persists until the next command
            if (!s_bal_hold_said && !s_bal.aborted()) {
                s_bal_hold_said = true;
                say(out, "smooth pose done (%ld ms); balance holding on %c stance\r\n", el, s_bal_side);
            }
        } else if (s_sw.on) {
            // the sweep rides on the held pose: keep streaming
        } else {
            s_traj_active = false;
            say(out, "smooth pose done (%ld ms)\r\n", el);
        }
    }
}

void homeVerify(Sink out) {
    if (!s_home_pending) return;
    if (xTaskGetTickCount() < s_home_deadline) return;
    if (robot::g_ctrl_owns_bus.load() ||
        robot::g_mode_request.load() == robot::Mode::kRun) {
        // Armed in the meantime: that request's verdict already replaced
        // ours, and the bus is not the CLI's to read. Say so, store nothing.
        s_home_pending = false;
        out("home readback skipped -- the loop was armed before the slew "
            "finished\r\n");
        return;
    }
    scsbus::Bus* bus = claimBus(out);
    if (!bus) {
        s_home_pending = false;
        robot::g_arm_result.store(
            static_cast<uint8_t>(linkproto::ArmResult::kHomeNotReached));
        return;
    }
    if (s_home_stage < 4) {
        // the play take-up: one hip at a time, out then back to zero
        ++s_home_stage;
        const obs::Calibration& cal = robot::calibration();
        int32_t tgt[obs::kNumBusJoints];
        memcpy(tgt, s_home_tgt, sizeof tgt);
        const bool left = s_home_stage <= 2;
        const bool outward = (s_home_stage % 2) == 1;
        if (outward) {
            // abduction is +roll on the LEFT joint and -roll on the RIGHT in
            // the joint frame (mech_envelope.h / servo-map.md); the cal dir
            // maps joint sign to servo ticks
            const int b = left ? kBusLRoll : kBusRRoll;
            const float deg = left ? kHomeWiggleDeg : -kHomeWiggleDeg;
            const float ticks = deg * (4096.0f / 360.0f) * static_cast<float>(cal.dir[b]);
            tgt[b] = clampToJointRange(obs::kBusServoId[b],
                                       s_home_tgt[b] + static_cast<int32_t>(ticks + (ticks >= 0 ? 0.5f : -0.5f)),
                                       out);
        }
        if (!startSmooth(bus, tgt, s_home_on, kHomeWiggleMs, out, "home")) {
            s_home_pending = false;
            robot::g_arm_result.store(
                static_cast<uint8_t>(linkproto::ArmResult::kHomeNotReached));
#if BIMO_POWER_LITE
            railBenchDone();    // the home is over, and nothing else wants this rail
#endif
            return;
        }
        say(out, "home: %s hip %s (%.0f deg, play take-up)\r\n",
            left ? "L" : "R", outward ? "out" : "back",
            static_cast<double>(kHomeWiggleDeg));
        s_home_deadline = xTaskGetTickCount()
                          + pdMS_TO_TICKS(kHomeWiggleMs + kHomeWiggleSettleMs);
        return;
    }
    s_home_pending = false;
    int off = 0, n = 0;
    for (int b = 0; b < obs::kNumBusJoints; ++b) {
        if (!s_home_on[b]) continue;
        ++n;
        int32_t cur = 0;
        const uint8_t id = obs::kBusServoId[b];
        if (bus->readPosition(id, cur) != scsbus::Status::kOk) {
            say(out, "home readback: id %u did not answer\r\n", id);
            ++off;
            continue;
        }
        const int32_t d = cur - s_home_tgt[b];
        if (d > kHomeTolTicks || d < -kHomeTolTicks) {
            say(out, "home readback: %s id %u at %ld, zero %ld (%+ld ticks)\r\n",
                obs::kBusJointNames[b], id, static_cast<long>(cur),
                static_cast<long>(s_home_tgt[b]), static_cast<long>(d));
            ++off;
        }
    }
    // Tom 2026-09-13: "zeroing the servos implies released torque". Gear
    // friction holds the stand; arming re-engages torque.
    const scsbus::Status rs = bus->torqueEnable(scsbus::kBroadcastId, false);
    if (off == 0) {
        say(out, "home readback: all %d joints at their zeros -- torque "
                 "RELEASED (%s); arm to walk\r\n", n, statusName(rs));
        robot::g_arm_result.store(
            static_cast<uint8_t>(linkproto::ArmResult::kDisarmedHome));
    } else {
        say(out, "home readback: %d joint(s) OFF their zeros -- the reset did "
            "not take; check `scan`, torque, pack\r\n", off);
        robot::g_arm_result.store(
            static_cast<uint8_t>(linkproto::ArmResult::kHomeNotReached));
    }
    // Power lite: released, so the rail goes too, unless it was asked for by name.
#if BIMO_POWER_LITE
    railBenchDone();
#endif
}

uint32_t recorderTick() {
    const bool ticked = s_rec_ticked;
    s_rec_ticked = false;
    robot::flight::houseTick();
    if (!robot::flight::enabled()) return 0;
    // Armed: ctrl records every tick itself, and the bus is not ours.
    if (robot::g_ctrl_owns_bus.load() ||
        robot::g_mode_request.load() == robot::Mode::kRun) {
        return 0;
    }
    robot::flight::BenchView v;
    if (ticked) {
        v.source = flightrec::Source::kBenchPose;
        v.t0_us = s_rec_t0;
        v.work_us = s_rec_work_us;
        v.traj_active = true;
        v.wrote = s_rec_wrote;
        v.on = s_traj_on;
        v.nominal = s_traj_nom;
        v.goal = s_traj_sent;
        v.speed = s_traj_spd;
        v.written = s_rec_written;
    } else if (!s_traj_active && robot::flight::idleDue()) {
        v.source = flightrec::Source::kBenchIdle;
        v.t0_us = esp_timer_get_time();
    } else {
        return 0;
    }
    v.home_pending = s_home_pending;
    v.home_stage = static_cast<uint8_t>(s_home_stage);
    v.bal_engaged = s_bal.engaged() || s_trim.engaged();
    flightrec::Balance& b = v.bal;
    if (s_trim.engaged()) {
        // the stance trim shares the balance block: state 5-9 (balance::TrimState), integral = the learned
        // trim T of the stance side, u = hike (rad, the stepper's convention), hip_* = the joint correction
        b.state = static_cast<uint8_t>(s_trim.state());
        b.side = static_cast<uint8_t>(s_trim.side());
        b.ankle_bus = -1;
        b.hip_bus = static_cast<int8_t>(s_trim_bh);
        b.ref = s_trim.ref();
        b.err = s_trim.err();
        b.integral = s_trim.learned(s_trim.side());
        b.u = s_trim.hike();
        b.rate = 0.0f;
        b.roll = s_trim_roll;
        b.ankle_rad = 0.0f;
        b.hip_rad = s_trim.hipJoint();
        b.ankle_ticks = 0;
        b.hip_ticks = flightrec::sat16(s_trim_dth);
        b.clamps = s_trim_clamps;
#if BIMO_POWER_LITE
        if (!robot::rail::busUp()) return robot::flight::recordBench(nullptr, v);
#endif
        return robot::flight::recordBench(robot::g_bus, v);
    }
    b.state = static_cast<uint8_t>(s_bal.state());
    b.side = s_bal.engaged() ? static_cast<uint8_t>(s_bal_side) : 0;
    b.ankle_bus = static_cast<int8_t>(s_bal_ba);
    b.hip_bus = static_cast<int8_t>(s_bal_bh);
    b.ref = s_bal.ref();
    b.err = s_bal.err();
    b.integral = s_bal.integral();
    b.u = s_bal.u();
    b.rate = s_bal.rate();
    b.roll = s_bal_roll;
    b.ankle_rad = s_bal.ankle();
    b.hip_rad = s_bal.hip();
    b.ankle_ticks = flightrec::sat16(s_bal_dta);
    b.hip_ticks = flightrec::sat16(s_bal_dth);
    b.clamps = s_bal_clamps;
    // No SYNC READ with the rail off: every servo would cost its whole timeout.
#if BIMO_POWER_LITE
    if (!robot::rail::busUp()) return robot::flight::recordBench(nullptr, v);
#endif
    return robot::flight::recordBench(robot::g_bus, v);
}

// -- imu -------------------------------------------------------------------
//
// This is the bring-up tool, and its most important subcommand is `raw`.
// The board stands vertical and transverse in the pelvis recess, so the
// mounting rotation is ~90 degrees rather than a trim, and no amount of
// reading the schematic tells you reliably which physical axis the chip calls
// X. Tilting the board by hand while watching `imu raw` does.
// ---------------------------------------------------------------------------
// `bno`: an accelerometer breakout glued to a bench lever and wired to header
// P1 "IIC" -- Plan B bench (issue #73), 2026-10-02. The servo's own telemetry
// stops near 15 Hz, in its own axis, at 1 tick; this sees shaking above that
// and out of plane. Two chips are understood:
//   BNO055 at 0x28/0x29: register map, ACCONLY mode, +-4 g, 1 kHz bandwidth
//   BNO08x at 0x4B/0x4A (e.g. a "GY-BNO08X" board): SHTP packets; the
//     calibrated Accelerometer report (0x01, Q8 m/s^2) is enabled at 400 Hz
//   bno            init: find the chip, configure it, print one sample
//   bno rec <ms>   record in the BACKGROUND (the CLI stays free for `move` /
//                  `pos`); replies with the esp_timer time it started
//   bno status     recording? samples so far
//   bno dump       print the samples (t_us since start, ax ay az in mg), free
// Bench only: it shares the I2C bus (and its lock) with the board IMU.
namespace {
enum class BnoKind { kNone, k055, k08x };
struct BnoSample { uint32_t t_us; int16_t x, y, z; };
void* s_bno_dev = nullptr;
BnoKind s_bno_kind = BnoKind::kNone;
uint8_t s_bno_addr = 0;
BnoSample* s_bno_buf = nullptr;
volatile int s_bno_n = 0;
int s_bno_cap = 0;
int s_bno_ms = 0;
volatile bool s_bno_rec = false;
int64_t s_bno_t0 = 0;
uint8_t s_shtp_seq[6] = {0};
uint8_t s_shtp_pkt[512];

imu::Qmi8658Imu* bnoBus() { return &robot::boardI2c(); }

// SHTP over I2C: a 4-byte header (length LSB, MSB with bit 15 = continuation,
// channel, sequence), the length counting the header. Read the header, then
// the whole packet (which repeats the header). Returns the length, 0 if none.
int shtpRead(uint8_t* pkt, int cap) {
    uint8_t h[4];
    if (!imu::Qmi8658Imu::devRawRead(s_bno_dev, h, 4)) return -1;
    int len = (h[0] | (h[1] << 8)) & 0x7FFF;
    if (len <= 4 || len == 0x7FFF) return 0;
    if (len > cap) len = cap;
    if (!imu::Qmi8658Imu::devRawRead(s_bno_dev, pkt, len)) return -1;
    return len;
}

bool shtpWrite(uint8_t chan, const uint8_t* payload, int n) {
    uint8_t pkt[32];
    const int len = n + 4;
    pkt[0] = static_cast<uint8_t>(len & 0xFF);
    pkt[1] = static_cast<uint8_t>(len >> 8);
    pkt[2] = chan;
    pkt[3] = s_shtp_seq[chan]++;
    memcpy(pkt + 4, payload, n);
    return imu::Qmi8658Imu::devRawWrite(s_bno_dev, pkt, len);
}

// Accelerometer reports (0x01) out of one channel-3 packet, in mg; returns how
// many it stored. Q8 m/s^2 -> mg is x * 1000 / (256 * 9.80665).
int bno08xParse(const uint8_t* pkt, int len, uint32_t t_us, BnoSample* out, int room) {
    if (len < 5 || pkt[2] != 3) return 0;
    int i = 4, n = 0;
    while (i < len && n < room) {
        const uint8_t id = pkt[i];
        if (id == 0xFB || id == 0xFA) { i += 5; continue; }       // timebase / rebase
        if (id == 0x01 && i + 10 <= len) {
            const int16_t x = static_cast<int16_t>(pkt[i + 4] | (pkt[i + 5] << 8));
            const int16_t y = static_cast<int16_t>(pkt[i + 6] | (pkt[i + 7] << 8));
            const int16_t z = static_cast<int16_t>(pkt[i + 8] | (pkt[i + 9] << 8));
            out[n].t_us = t_us;
            out[n].x = static_cast<int16_t>(x * 1000L / 2510L);    // 256 * 9.80665 = 2510.5
            out[n].y = static_cast<int16_t>(y * 1000L / 2510L);
            out[n].z = static_cast<int16_t>(z * 1000L / 2510L);
            ++n;
            i += 10;
            continue;
        }
        break;                                                     // unknown report: stop
    }
    return n;
}

bool bno08xEnableAccel(uint32_t interval_us) {
    uint8_t p[17] = {0};
    p[0] = 0xFD;                     // Set Feature
    p[1] = 0x01;                     // Accelerometer (calibrated, Q8 m/s^2)
    p[5] = interval_us & 0xFF; p[6] = (interval_us >> 8) & 0xFF;
    p[7] = (interval_us >> 16) & 0xFF; p[8] = (interval_us >> 24) & 0xFF;
    return shtpWrite(2, p, sizeof p);
}

void bnoTask(void*) {
    TickType_t last = xTaskGetTickCount();
    const int64_t t0 = s_bno_t0;
    while (s_bno_n < s_bno_cap && esp_timer_get_time() - t0 < int64_t(s_bno_ms) * 1000) {
        const int64_t t = esp_timer_get_time();
        if (s_bno_kind == BnoKind::k055) {
            uint8_t raw[6];
            if (imu::Qmi8658Imu::devRead(s_bno_dev, 0x08, raw, 6)) {
                BnoSample& b = s_bno_buf[s_bno_n];
                b.t_us = static_cast<uint32_t>(t - t0);
                b.x = static_cast<int16_t>(raw[0] | (raw[1] << 8));
                b.y = static_cast<int16_t>(raw[2] | (raw[3] << 8));
                b.z = static_cast<int16_t>(raw[4] | (raw[5] << 8));
                s_bno_n = s_bno_n + 1;
            }
        } else {
            for (int k = 0; k < 4; ++k) {            // drain what is queued
                const int len = shtpRead(s_shtp_pkt, sizeof s_shtp_pkt);
                if (len <= 0) break;
                s_bno_n = s_bno_n + bno08xParse(s_shtp_pkt, len, static_cast<uint32_t>(t - t0),
                                                &s_bno_buf[s_bno_n], s_bno_cap - s_bno_n);
            }
        }
        vTaskDelayUntil(&last, 1);          // 1 tick = 1 ms (CONFIG_FREERTOS_HZ 1000)
    }
    s_bno_rec = false;
    vTaskDelete(nullptr);
}

bool bnoFind() {
    const uint8_t cands[][2] = {{0x28, 0}, {0x29, 0}, {0x4B, 1}, {0x4A, 1}};
    for (const auto& c : cands) {
        void* d = bnoBus()->addDevice(c[0], 400000);
        if (!d) continue;
        uint8_t tmp[4];
        const bool ok = c[1] == 0 ? imu::Qmi8658Imu::devRead(d, 0x00, tmp, 1)
                                  : imu::Qmi8658Imu::devRawRead(d, tmp, 4);
        if (ok) {
            s_bno_dev = d; s_bno_addr = c[0];
            s_bno_kind = c[1] == 0 ? BnoKind::k055 : BnoKind::k08x;
            return true;
        }
        i2c_master_bus_rm_device(static_cast<i2c_master_dev_handle_t>(d));
    }
    return false;
}
}  // namespace

void cmdBno(Sink out, int argc, char** argv) {
    const char* sub = argc >= 2 ? argv[1] : "init";
    if (!strcmp(sub, "init")) {
        if (s_bno_rec) { out("bno: recording -- `bno status`\r\n"); return; }
        if (s_bno_dev == nullptr && !bnoFind()) {
            out("bno: nothing at 0x28/0x29/0x4A/0x4B -- `imu scan`; check 3V3/GND/SD/SC\r\n");
            return;
        }
        if (s_bno_kind == BnoKind::k055) {
            uint8_t id = 0;
            imu::Qmi8658Imu::devRead(s_bno_dev, 0x00, &id, 1);
            // CONFIG mode, page 1: ACC_Config = +-4 g | 1000 Hz bandwidth | normal
            // power (0b000_111_01 = 0x1D); page 0: accel unit mg; then ACCONLY.
            bool ok = imu::Qmi8658Imu::devWrite(s_bno_dev, 0x3D, 0x00);
            vTaskDelay(pdMS_TO_TICKS(25));
            ok = ok && imu::Qmi8658Imu::devWrite(s_bno_dev, 0x07, 0x01);
            ok = ok && imu::Qmi8658Imu::devWrite(s_bno_dev, 0x08, 0x1D);
            uint8_t acc_cfg = 0;
            ok = ok && imu::Qmi8658Imu::devRead(s_bno_dev, 0x08, &acc_cfg, 1);
            ok = ok && imu::Qmi8658Imu::devWrite(s_bno_dev, 0x07, 0x00);
            ok = ok && imu::Qmi8658Imu::devWrite(s_bno_dev, 0x3B, 0x01);
            ok = ok && imu::Qmi8658Imu::devWrite(s_bno_dev, 0x3D, 0x01);
            vTaskDelay(pdMS_TO_TICKS(20));
            uint8_t raw[6] = {0};
            ok = ok && imu::Qmi8658Imu::devRead(s_bno_dev, 0x08, raw, 6);
            say(out, "bno: BNO055 at 0x%02X, chip id 0x%02X (want 0xA0), ACC_Config 0x%02X (want 0x1D), "
                     "%s; a = %d %d %d mg\r\n", s_bno_addr, id, acc_cfg, ok ? "READY" : "CONFIG FAILED",
                static_cast<int16_t>(raw[0] | (raw[1] << 8)),
                static_cast<int16_t>(raw[2] | (raw[3] << 8)),
                static_cast<int16_t>(raw[4] | (raw[5] << 8)));
            return;
        }
        // BNO08x: drain the start-up advertisement / reset messages, enable the
        // accelerometer at 400 Hz, then wait for the first report.
        int drained = 0;
        for (int k = 0; k < 40; ++k) {
            const int len = shtpRead(s_shtp_pkt, sizeof s_shtp_pkt);
            if (len > 0) { ++drained; continue; }
            vTaskDelay(pdMS_TO_TICKS(10));
        }
        const bool en = bno08xEnableAccel(2500);
        BnoSample one = {0, 0, 0, 0};
        int got = 0, pkts = 0;
        for (int k = 0; k < 100 && !got; ++k) {
            const int len = shtpRead(s_shtp_pkt, sizeof s_shtp_pkt);
            if (len > 0) { ++pkts; got = bno08xParse(s_shtp_pkt, len, 0, &one, 1); }
            else vTaskDelay(pdMS_TO_TICKS(5));
        }
        say(out, "bno: BNO08x at 0x%02X, drained %d start-up packet(s), Set Feature %s, %d packet(s) "
                 "after; %s a = %d %d %d mg\r\n", s_bno_addr, drained, en ? "sent" : "FAILED", pkts,
            got ? "READY" : "NO ACCEL REPORT YET", one.x, one.y, one.z);
        return;
    }
    if (!strcmp(sub, "rec")) {
        if (s_bno_rec) { out("bno: already recording\r\n"); return; }
        if (s_bno_dev == nullptr) { out("bno: run `bno` (init) first\r\n"); return; }
        const long ms = argc >= 3 ? atol(argv[2]) : 2000;
        free(s_bno_buf);
        s_bno_buf = nullptr;
        s_bno_n = 0;
        int cap = static_cast<int>(ms * 11 / 10) + 16;
        const size_t room = heap_caps_get_largest_free_block(MALLOC_CAP_8BIT);
        const int fits = static_cast<int>((room > 16384 ? room - 16384 : 0) / sizeof(BnoSample));
        if (cap > fits) cap = fits;
        if (cap < 100) { say(out, "bno: no room (%u B free)\r\n", unsigned(room)); return; }
        s_bno_buf = static_cast<BnoSample*>(malloc(cap * sizeof(BnoSample)));
        if (!s_bno_buf) { out("bno: malloc failed\r\n"); return; }
        s_bno_cap = cap;
        s_bno_ms = static_cast<int>(ms);
        s_bno_t0 = esp_timer_get_time();
        s_bno_rec = true;
        if (xTaskCreatePinnedToCore(bnoTask, "bno", 3072, nullptr, 5, nullptr, 0) != pdPASS) {
            s_bno_rec = false;
            out("bno: task create failed\r\n");
            return;
        }
        say(out, "bno rec: started t0_us %lld, %ld ms, room for %d samples\r\n",
            static_cast<long long>(s_bno_t0), ms, cap);
        return;
    }
    if (!strcmp(sub, "status")) {
        say(out, "bno: %s, %d samples\r\n", s_bno_rec ? "RECORDING" : "idle", int(s_bno_n));
        return;
    }
    if (!strcmp(sub, "dump")) {
        if (s_bno_rec) { out("bno: still recording\r\n"); return; }
        say(out, "bno dump n=%d t0_us=%lld\r\n", int(s_bno_n), static_cast<long long>(s_bno_t0));
        for (int i = 0; i < s_bno_n; ++i) {
            const BnoSample& b = s_bno_buf[i];
            say(out, "%lu %d %d %d\r\n", static_cast<unsigned long>(b.t_us), b.x, b.y, b.z);
            if ((i & 63) == 63) vTaskDelay(1);   // let the UART drain
        }
        out("bno dump end\r\n");
        free(s_bno_buf);
        s_bno_buf = nullptr;
        s_bno_n = 0;
        return;
    }
    out("usage: bno | bno rec <ms> | bno status | bno dump\r\n");
}

// ---------------------------------------------------------------------------
// `stream`: one servo through a minimum-jerk sweep, streamed FROM THE BOARD at
// the control loop's own 50 Hz -- Plan B bench (issue #73), 2026-10-02. The
// host can only stream ~15-24 Hz over the CLI; this runs the real rate.
//   stream <id> <from> <to> <ms> <mode> [lead_ms] [acc]
//     mode 0: the control loop's rule -- target on the curve now, goal speed
//             obs::goalSpeedSteps(target, present) (= gap/20 ms x 1.25, floor
//             50), acceleration 0 (unlimited); exactly ctrl_task's write
//     mode 1: matched -- target `lead_ms` ahead on the curve, goal speed = the
//             curve's own speed there (floor 20), acceleration register `acc`
//   stream status | stream dump   (t_ms target pos spd load per tick)
// Runs in a background task; send NO other servo-bus command until `stream
// status` says idle. Torque must already be on (the host's hold); it leaves the
// servo holding the end target.
namespace {
struct StreamLog { uint16_t t_ms; int16_t tgt, pos, spd, load; };
constexpr int kStreamMax = 700;
StreamLog s_slog[kStreamMax];
volatile int s_sn = 0;
volatile bool s_srun = false;
struct StreamCfg { uint8_t id; int32_t from, to; int ms, mode, lead_ms, acc; } s_scfg;

float mjPos(float x) { x = x < 0 ? 0 : (x > 1 ? 1 : x); return x * x * x * (10 - 15 * x + 6 * x * x); }
float mjVel(float x) { if (x <= 0 || x >= 1) return 0; return 30 * x * x * (1 - 2 * x + x * x); }

void streamTask(void*) {
    scsbus::Bus* bus = robot::g_bus;
    // cppcheck-suppress redundantCopyLocalConst -- a snapshot on purpose: the
    // sweep runs on its own config, never re-reading the CLI's global.
    const StreamCfg c = s_scfg;
    const float d = static_cast<float>(c.to - c.from), T = c.ms / 1000.0f;
    TickType_t last = xTaskGetTickCount();
    const int64_t t0 = esp_timer_get_time();
    const int ticks = c.ms / 20 + 25;                      // the sweep + 0.5 s of hold
    for (int k = 0; k <= ticks && s_sn < kStreamMax; ++k) {
        // The bus has one driver while benched: the bench lock's holder
        // (bench_loop.h). Per tick, so the bench loop (the recorder's idle
        // read, the guards) still runs between this task's transactions.
        robot::bench::lock();
        // Armed since the last tick: the bus is ctrl's, and ctrl takes no lock.
        // Arming holds the lock, so it cannot happen inside this tick.
        if (robot::g_mode_request.load() != robot::Mode::kBench || robot::g_ctrl_owns_bus.load()) {
            robot::bench::unlock();
            break;
        }
        const float t = (esp_timer_get_time() - t0) / 1e6f;
        scsbus::Feedback fb{};
        const bool ok = bus->readFeedback(c.id, fb) == scsbus::Status::kOk;
        float tq = c.mode == 1 ? t + c.lead_ms / 1000.0f : t;
        const int32_t tgt = c.from + static_cast<int32_t>(lrintf(d * mjPos(tq / T)));
        uint16_t spd;
        uint8_t acc;
        if (c.mode == 1) {
            float v = fabsf(d) * mjVel(tq / T) / T;
            spd = static_cast<uint16_t>(v < 20 ? 20 : (v > 3400 ? 3400 : v));
            acc = static_cast<uint8_t>(c.acc);
        } else {
            spd = obs::goalSpeedSteps(tgt, ok ? fb.position : tgt);
            acc = 0;
        }
        const uint8_t ids[1] = {c.id};
        const int32_t tg[1] = {tgt};
        const uint16_t sp[1] = {spd};
        bus->syncWritePositions(ids, tg, sp, 1, acc);
        robot::bench::unlock();
        StreamLog& L = s_slog[s_sn];
        L.t_ms = static_cast<uint16_t>(t * 1000);
        L.tgt = static_cast<int16_t>(tgt);
        L.pos = static_cast<int16_t>(ok ? fb.position : -1);
        L.spd = static_cast<int16_t>(ok ? fb.speed : 0);
        L.load = static_cast<int16_t>(ok ? fb.load : 0);
        s_sn = s_sn + 1;
        vTaskDelayUntil(&last, pdMS_TO_TICKS(20));          // the control loop's 50 Hz
    }
    s_srun = false;
    vTaskDelete(nullptr);
}
}  // namespace

void cmdStream(Sink out, int argc, char** argv) {
    if (argc >= 2 && !strcmp(argv[1], "status")) {
        say(out, "stream: %s, %d ticks\r\n", s_srun ? "RUNNING" : "idle", int(s_sn));
        return;
    }
    if (argc >= 2 && !strcmp(argv[1], "dump")) {
        if (s_srun) { out("stream: still running\r\n"); return; }
        say(out, "stream dump n=%d\r\n", int(s_sn));
        for (int i = 0; i < s_sn; ++i) {
            const StreamLog& L = s_slog[i];
            say(out, "%u %d %d %d %d\r\n", unsigned(L.t_ms), L.tgt, L.pos, L.spd, L.load);
            if ((i & 63) == 63) vTaskDelay(1);
        }
        out("stream dump end\r\n");
        return;
    }
    if (argc < 6) {
        out("usage: stream <id> <from> <to> <ms> <mode 0|1> [lead_ms] [acc] | status | dump\r\n");
        return;
    }
    if (s_srun) { out("stream: already running\r\n"); return; }
    if (tetherOnly(out, "`stream` has no torque gate or envelope clamp")) return;
    if (s_hold_pending) {    // its goals, every 20 ms, would stiffen the servo again after the hold went limp
        out("busy: HOLDING -- `home` or `release` first\r\n");
        return;
    }
    if (!claimBus(out)) return;
    s_scfg = StreamCfg{static_cast<uint8_t>(atol(argv[1])), atol(argv[2]), atol(argv[3]),
                       static_cast<int>(atol(argv[4])), static_cast<int>(atol(argv[5])),
                       argc >= 7 ? static_cast<int>(atol(argv[6])) : 40,
                       argc >= 8 ? static_cast<int>(atol(argv[7])) : 0};
    if (s_scfg.ms < 200 || s_scfg.ms > 12000 || s_scfg.from < 0 || s_scfg.from > 4095 ||
        s_scfg.to < 0 || s_scfg.to > 4095) {
        out("stream: ms 200-12000, positions 0-4095\r\n");
        return;
    }
    s_sn = 0;
    s_srun = true;
    // Priority 3, the bench loop's: it takes the bench lock every tick, and a
    // waiter above 3 would lift housekeeping (the holder, core 0) over the
    // IMU sampler and the link tasks (bench_loop.h).
    if (xTaskCreatePinnedToCore(streamTask, "stream", 4096, nullptr, 3, nullptr, 1) != pdPASS) {
        s_srun = false;
        out("stream: task create failed\r\n");
        return;
    }
    say(out, "stream: started id %d %ld -> %ld in %d ms, mode %d, lead %d ms, acc %d\r\n",
        s_scfg.id, static_cast<long>(s_scfg.from), static_cast<long>(s_scfg.to), s_scfg.ms,
        s_scfg.mode, s_scfg.lead_ms, s_scfg.acc);
}

// True (and says why) while the bench pose stream -- a `pose`, `balance`,
// `track play`, or a trace tail -- is running. Those run in cli::poseTick on
// the bench loop task, which needs the bench lock every iteration; a CLI line
// runs with that lock held, so a command that blocks blocks the loop for as
// long as it runs (#297). Its reply no longer does (bench_loop.h).
static bool benchLoopBusy(Sink out, const char* what) {
    if (!s_traj_active && !s_track_on && !s_trace_on) return false;
    // Two writes: the whole line is longer than say()'s 128 B buffer.
    say(out, "imu %s: refused -- the bench loop is playing (%s) and this would hold its lock past a tick; ", what,
        s_track_on ? "a track" : "a pose stream");
    out("`track stop` / let it finish first\r\n");
    return true;
}

bool benchLoopPlaying() { return s_traj_active || s_track_on || s_trace_on; }

bool benchHoldsReplies() {
    return benchLoopPlaying() || s_home_pending || s_hold_pending || s_fall.fallen() ||
           robot::g_mode_request.load() == robot::Mode::kRun || robot::g_ctrl_owns_bus.load();
}

// The same rule for every CLI line (#297): while the bench loop plays, a line
// that can block this task for more than ~10 ms (half a 20 ms tick) is refused
// with the reason; the loop's own commands, the stop / disarm / safety paths
// and the takeovers run (wcli::benchLoopRefusal has the list, the record the
// audit). `cmdImu` keeps its own gate too.
static bool benchLoopRefuses(Sink out, const char* line, const char* cmd) {
    if (!s_traj_active && !s_track_on && !s_trace_on) return false;
    const char* why = wcli::benchLoopRefusal(line);
    if (!why) return false;
    say(out, "%s: refused -- the bench loop is playing (%s) and this would hold its lock past a tick: ", cmd,
        s_track_on ? "a track" : "a pose stream");
    out(why);
    // A pose stream outlives its move while `balance` or the trim holds: say how to end that too.
    out(s_track_on ? "; `track stop` / let it finish first\r\n"
                   : "; let the pose finish, or `balance off` / `trim off` to end a hold\r\n");
    return true;
}

void cmdImu(Sink out, int argc, char** argv) {
    imu::Qmi8658Imu* dev = robot::onboardImu();

    if (argc >= 2 && !strcmp(argv[1], "scan")) {
        // Bus scan works even with no IMU: that is the point when the part is
        // NOT answering and you need to know whether anything is out there.
        // The board's bus object even on the stub: a second object would reset
        // the pins under the INA219's device (main/pack_sense.cpp).
        imu::Qmi8658Imu* d = &robot::boardI2c();
        uint8_t found[16];
        const int n = d->scanBus(found, 16);
        if (!n) {
            say(out, "i2c GPIO %d/%d @ %d Hz: NOTHING answered\r\n",
                static_cast<int>(board::kI2cSda),
                static_cast<int>(board::kI2cScl), board::kI2cHz);
            out("  the board's own sensors live on this bus, so an empty scan\r\n"
                "  means the bus is wrong or held, not that a part is missing\r\n");
            return;
        }
        say(out, "i2c GPIO %d/%d @ %d Hz: %d device(s)\r\n",
            static_cast<int>(board::kI2cSda), static_cast<int>(board::kI2cScl),
            board::kI2cHz, n);
        for (int i = 0; i < n; ++i) {
            const char* who = "?";
            switch (found[i]) {
                case 0x6B: case 0x6A: who = "QMI8658C  6-axis IMU"; break;
                case 0x0C: who = "AK09918C  magnetometer (unused)"; break;
                case 0x77: who = "BMP280    barometer (unused)"; break;
                case 0x42: who = "INA219    pack voltage (`volt`, `batt`)"; break;
                case 0x4A: case 0x4B: who = "BNO08x    (P1; bench accelerometer, `bno`)"; break;
                case 0x28: case 0x29: who = "BNO055    (bench accelerometer, `bno`)"; break;
                default: break;
            }
            say(out, "  0x%02X  %s\r\n", found[i], who);
        }
        return;
    }

    if (argc >= 2 && !strcmp(argv[1], "reinit")) {
        // bench-only: recover a hung bus and re-init the QMI without a
        // flash. Must sit ABOVE the stub check: a flash that resets the board
        // mid-read leaves SDA held and boot falls back to the stub. If it comes back, the sampler task keeps reading it (it
        // holds the same object); if we booted on the stub, say so.
        if (robot::g_mode_request.load() != robot::Mode::kBench ||
            robot::g_ctrl_owns_bus.load()) {
            out("busy: `bench` first -- the IMU is silent while it restarts, which ends an armed run\r\n");
            return;
        }
        if (s_hold_pending) {
            say(out, "busy: HOLDING -- `home` or `release` first: the IMU is silent while it restarts%s\r\n",
                s_fall_on ? ", which makes a hold limp" : "");
            return;
        }
        out(robot::imuReinitLive() ? "imu reinit: QMI8658C is back\r\n"
                            : "imu reinit: still not answering (power-cycle the board)\r\n");
        return;
    }
    if (!dev) {
        out("imu: running on the STUB -- the QMI8658C did not answer at boot\r\n"
            "  `imu scan` to see what is on the bus\r\n");
        return;
    }

    if (argc >= 2 && !strcmp(argv[1], "gscale")) {
        // per-axis gyro scale (SENSOR frame). `imu gscale` prints; three
        // numbers set + save to NVS. Measured with tools/imu_scale_check.py.
        if (argc >= 5) {
            if (tetherOnly(out, "`imu gscale` saves to NVS")) return;
            float gs[3];
            for (int i = 0; i < 3; ++i) gs[i] = static_cast<float>(atof(argv[2 + i]));
            for (int i = 0; i < 3; ++i) {
                if (!(gs[i] > 0.5f && gs[i] < 2.0f)) { out("gscale: each factor must be in (0.5, 2)\r\n"); return; }
            }
            dev->setGyroScale(gs);
            out(robot::imuGyroScaleSave(gs) ? "gscale saved to NVS\r\n" : "gscale: NVS save FAILED\r\n");
        }
        float cur[3];
        dev->gyroScale(cur);
        say(out, "gyro scale (sensor frame): x %.4f y %.4f z %.4f\r\n",
            static_cast<double>(cur[0]), static_cast<double>(cur[1]), static_cast<double>(cur[2]));
        return;
    }
    if (argc >= 2 && !strcmp(argv[1], "avg")) {
        if (argc >= 3) robot::imuSetAverage(!strcmp(argv[2], "on"));
        say(out, "imu avg: %s (gyro handed to the loop is the %s)\r\n",
            robot::imuAverage() ? "on" : "off",
            robot::imuAverage() ? "tick average of ~5 samples" : "latest 4 ms sample");
        return;
    }
    if (argc >= 2 && !strcmp(argv[1], "ring")) {
        const int ms = argc >= 3 ? static_cast<int>(num(argv[2], 2000)) : 2000;
        robot::RingStats r;
        if (!robot::imuRing(ms, r)) {
            out(r.no_memory ? "imu ring: no memory for the window -- ask for fewer ms\r\n"
                            : "imu ring: not enough samples\r\n");
            return;
        }
        say(out, "imu ring: last %d ms, %d samples @ %d ms; horizontal gyro peak %.3f rad/s, "
                 "RMS first/last quarter %.4f/%.4f, ~%.1f Hz\r\n",
            ms, r.n, robot::kImuPeriodMs, static_cast<double>(r.peak),
            static_cast<double>(r.rms_first), static_cast<double>(r.rms_last),
            static_cast<double>(r.f_hz));
        say(out, "  integral over the window (deg, body frame): x %.2f y %.2f z %.2f; mean rate (rad/s) %.4f %.4f %.4f\r\n",
            static_cast<double>(r.integ[0] * 57.2958f), static_cast<double>(r.integ[1] * 57.2958f),
            static_cast<double>(r.integ[2] * 57.2958f), static_cast<double>(r.mean[0]),
            static_cast<double>(r.mean[1]), static_cast<double>(r.mean[2]));
        out("  envelope (mrad/s per 50 ms):");
        for (int i = 0; i < r.nbins; ++i) say(out, " %d", static_cast<int>(r.env[i] * 1000.0f + 0.5f));
        out("\r\n");
        return;
    }
    // The diagnostics below block for tens of ms to seconds. They run on the
    // housekeeping task, which also runs the bench pose stream and the track
    // player (cli::poseTick): while that plays, any of them stalls the loop
    // (#297). Refused then, with the reason. `imu raw 1` is one read (~2 ms;
    // tools/board_bridge.py polls it) and stays allowed; `imu raw <n>` waits
    // 100 ms between samples.
    const bool raw_many = argc >= 3 && !strcmp(argv[1], "raw") && atoi(argv[2]) > 1;
    if (argc >= 2 && (!strcmp(argv[1], "time") || raw_many || !strcmp(argv[1], "ae") ||
                      (!strcmp(argv[1], "bias") && !(argc >= 3 && !strcmp(argv[2], "online"))))) {
        if (benchLoopBusy(out, argv[1])) return;
    }
    if (argc >= 2 && !strcmp(argv[1], "time")) {
        // What a read costs the tick. firmware-design section 4 budgeted
        // ~1.0 ms for the BNO085's SH-2 reports and never got to check it,
        // because no IMU was ever fitted. This one is fitted. (The plain
        // `imu` printed this line until 2026-11-25; #297.)
        const int64_t t0 = esp_timer_get_time();
        constexpr int kN = 50;
        for (int i = 0; i < kN; ++i) {
            imu::Sample tmp{};
            dev->read(tmp);
        }
        const int64_t t1 = esp_timer_get_time();
        say(out, "read     %.3f ms mean of %d (I2C burst + fusion), 20 ms tick\r\n",
            static_cast<double>(t1 - t0) / (kN * 1000.0), kN);
        return;
    }
    if (argc >= 2 && !strcmp(argv[1], "raw")) {
        int n = (argc >= 3) ? atoi(argv[2]) : 1;
        if (n < 1) n = 1;
        if (n > 200) n = 200;
        out("sensor frame, mount NOT applied -- accel m/s2, gyro rad/s\r\n");
        for (int i = 0; i < n; ++i) {
            float a[3], g[3];
            if (!dev->readRaw(a, g)) { out("read failed\r\n"); return; }
            const float mag = sqrtf(a[0]*a[0] + a[1]*a[1] + a[2]*a[2]);
            say(out, "a % 7.3f % 7.3f % 7.3f  |a| %5.3f   g % 7.4f % 7.4f % 7.4f\r\n",
                static_cast<double>(a[0]), static_cast<double>(a[1]),
                static_cast<double>(a[2]), static_cast<double>(mag),
                static_cast<double>(g[0]), static_cast<double>(g[1]),
                static_cast<double>(g[2]));
            if (n > 1) vTaskDelay(pdMS_TO_TICKS(100));
        }
        return;
    }

    if (argc >= 3 && !strcmp(argv[1], "bias") && !strcmp(argv[2], "online")) {
        // the online stand-still bias (fusion.h StillBias): status, on / off, save (NVS, tether only)
        const imu::StillBias* sb = dev->onlineBias();
        if (sb == nullptr) { out("imu bias online: not wired on this build\r\n"); return; }
        if (argc >= 4 && (!strcmp(argv[3], "on") || !strcmp(argv[3], "off"))) {
            robot::g_imu_bias_online.store(!strcmp(argv[3], "on"));
        } else if (argc >= 4 && !strcmp(argv[3], "save")) {
            if (tetherOnly(out, "`imu bias online save` writes NVS")) return;
            float b[3], m[4];
            sb->bias(b);
            const imu::Mount& cur = dev->mount();
            m[0] = cur.w; m[1] = cur.x; m[2] = cur.y; m[3] = cur.z;
            if (!robot::imuCalSave(b, m)) { out("NVS SAVE FAILED\r\n"); return; }
            robot::g_imu_cal_from_nvs = true;
            out("imu bias online: saved to NVS\r\n");
        } else if (argc >= 4) {
            out("usage: imu bias online [on|off|save]\r\n");
            return;
        }
        float b[3];
        sb->bias(b);
        say(out, "imu bias online %s (%s): bias % .3f % .3f % .3f deg/s (sensor frame); still %.1f s (learns after "
            "%.1f s), learned %.0f s since boot\r\n", robot::g_imu_bias_online.load() ? "ON" : "OFF",
            robot::g_imu_bias_allow.load() ? "allowed now" : "frozen: motion commanded or off",
            static_cast<double>(b[0]) * 57.29578, static_cast<double>(b[1]) * 57.29578,
            static_cast<double>(b[2]) * 57.29578, static_cast<double>(sb->stillFor()),
            static_cast<double>(sb->config().hold_s), static_cast<double>(sb->learnedFor()));
        return;
    }
    if (argc >= 2 && !strcmp(argv[1], "bias")) {
        if (tetherOnly(out, "`imu bias` saves to NVS")) return;
        if (robot::g_mode_request.load() != robot::Mode::kBench ||
            robot::g_ctrl_owns_bus.load()) {
            out("busy: `bench` first -- bias calibration writes driver state\r\n");
            return;
        }
        // Bias is orientation-dependent (MEMS g-sensitivity) and temperature-
        // dependent, so it does NOT transfer from the bench to the robot.
        // Measured on this board: calibrating flat on a desk and then bolting
        // it upright into the pelvis left 0.0187 rad/s on the sensor's y --
        // which the mount maps onto body z, i.e. straight into yaw, the one
        // axis gravity cannot correct. That was ~1 deg/s of heading drift,
        // 29 deg over a 30 s run. Recalibrating in place cut it to 0.07 deg/s.
        const imu::Mount& cur = dev->mount();
        if (cur.w == 1.0f && cur.x == 0.0f && cur.y == 0.0f && cur.z == 0.0f) {
            out("  NOTE: mount is still identity. Bias does not survive being\r\n"
                "  moved -- set the mount, then redo this in the robot's\r\n"
                "  STANDING pose, or the yaw will drift.\r\n");
        }
        out("hold the robot STILL for 2 s, in the pose it will RUN in...\r\n");
        float b[3], s[3];
        if (!dev->calibrateBias(b, s)) { out("calibration failed\r\n"); return; }
        say(out, "bias  % .5f % .5f % .5f rad/s\r\n",
            static_cast<double>(b[0]), static_cast<double>(b[1]),
            static_cast<double>(b[2]));
        say(out, "spread % .5f % .5f % .5f rad/s\r\n",
            static_cast<double>(s[0]), static_cast<double>(s[1]),
            static_cast<double>(s[2]));
        // Yaw has no gravity reference, so whatever bias survives here
        // integrates straight into heading error -- and `up` is
        // yaw-dependent. This is the number that decides whether the
        // horizontal channel is worth anything after 30 s.
        const float worst = fmaxf(fmaxf(fabsf(b[0]), fabsf(b[1])), fabsf(b[2]));
        say(out, "residual yaw drift ~%.1f deg after 30 s\r\n",
            static_cast<double>(fabsf(b[2]) * 30.0f * 57.2958f));
        // The threshold is set from the part's MEASURED noise floor on this
        // board, not from a guess. At 500 Hz ODR with the on-chip low-pass
        // off, a motionless board shows ~0.1-0.3 rad/s peak-to-peak, so a
        // tighter gate would fire every time and teach everyone to ignore it.
        // Real handling shows up well above this.
        if (s[0] > 0.6f || s[1] > 0.6f || s[2] > 0.6f) {
            out("  *** spread is large -- the robot MOVED. Redo it still. ***\r\n");
        }
        // The number that actually decides whether this calibration is worth
        // anything is the drift line above: bias stderr is sigma/sqrt(N), and
        // it lands around 3 mrad/s, i.e. a few degrees of heading per run.
        (void)worst;

        const imu::Mount& m = dev->mount();
        const float mq[4] = {m.w, m.x, m.y, m.z};
        if (robot::imuCalSave(b, mq)) {
            robot::g_imu_cal_from_nvs = true;
            out("saved to NVS -- survives a power cycle\r\n");
        } else {
            out("NVS SAVE FAILED -- this bias dies at the next reset\r\n");
        }
        return;
    }

    if (argc >= 2 && !strcmp(argv[1], "mount")) {
        if (argc < 6) {
            const imu::Mount& m = dev->mount();
            say(out, "mount % .5f % .5f % .5f % .5f (w x y z)\r\n",
                static_cast<double>(m.w), static_cast<double>(m.x),
                static_cast<double>(m.y), static_cast<double>(m.z));
            out("usage: imu mount <w> <x> <y> <z>   (sensor -> body)\r\n");
            out("  the board stands upright across the torso, so this is no small trim.\r\n");
            out("  Torso v9, from CAD: 0.5 -0.5 -0.5 0.5 (a prediction). Check it: lean\r\n");
            out("  the robot forward; projgrav.x must go negative and up.x positive\r\n");
            return;
        }
        if (tetherOnly(out, "`imu mount` saves to NVS")) return;
        float q[4];
        for (int i = 0; i < 4; ++i) q[i] = strtof(argv[2 + i], nullptr);
        const float n = sqrtf(q[0]*q[0] + q[1]*q[1] + q[2]*q[2] + q[3]*q[3]);
        if (n < 0.5f) { out("not a rotation (zero quaternion)\r\n"); return; }
        for (int i = 0; i < 4; ++i) q[i] /= n;
        imu::Mount m;
        m.w = q[0]; m.x = q[1]; m.y = q[2]; m.z = q[3];
        dev->setMount(m);
        dev->realign();          // the old estimate was in the old body frame
        float bias[3];
        dev->bias(bias);
        if (robot::imuCalSave(bias, q)) {
            robot::g_imu_cal_from_nvs = true;
            say(out, "mount % .5f % .5f % .5f % .5f saved\r\n",
                static_cast<double>(q[0]), static_cast<double>(q[1]),
                static_cast<double>(q[2]), static_cast<double>(q[3]));
        } else {
            out("NVS SAVE FAILED\r\n");
        }
        return;
    }

    if (argc >= 2 && !strcmp(argv[1], "ae")) {
        imu::Qmi8658Imu::AeDiag d;
        if (!dev->aeDiagnose(d)) { out("diagnose failed\r\n"); return; }
        say(out, "ctrl write %s   ctrl6 0x%02X (want 0x80)   ctrl7 0x%02X "
                 "(want 0x0B)   status0 0x%02X\r\n",
            d.ctrl_written ? "ok" : "FAILED", d.ctrl6, d.ctrl7, d.status0);
        out("dQ ");
        for (int i = 0; i < 8; ++i) say(out, "%02X ", d.dq_bytes[i]);
        out("\r\ndV ");
        for (int i = 0; i < 6; ++i) say(out, "%02X ", d.dv_bytes[i]);
        // Non-zero is NOT the same as valid, and the difference is the whole
        // point of this command. Decode with the documented scalings and let
        // the numbers speak: a stationary board must give dQ ~ (1,0,0,0) and
        // |dV| ~ g*dt, i.e. a few tenths of a m/s.
        float dq[4], dv[3], n = 0.0f;
        for (int i = 0; i < 4; ++i) {
            const int16_t r = static_cast<int16_t>(
                static_cast<uint16_t>(d.dq_bytes[i * 2]) |
                (static_cast<uint16_t>(d.dq_bytes[i * 2 + 1]) << 8));
            dq[i] = static_cast<float>(r) / 16384.0f;
            n += dq[i] * dq[i];
        }
        n = sqrtf(n);
        for (int i = 0; i < 3; ++i) {
            const int16_t r = static_cast<int16_t>(
                static_cast<uint16_t>(d.dv_bytes[i * 2]) |
                (static_cast<uint16_t>(d.dv_bytes[i * 2 + 1]) << 8));
            dv[i] = static_cast<float>(r) / 1024.0f;
        }
        say(out, "\r\ndQ Q14 % .4f % .4f % .4f % .4f  |dQ| %.4f (want 1.0)\r\n",
            static_cast<double>(dq[0]), static_cast<double>(dq[1]),
            static_cast<double>(dq[2]), static_cast<double>(dq[3]),
            static_cast<double>(n));
        say(out, "dV m/s % .3f % .3f % .3f  (want ~0.2 at rest)\r\n",
            static_cast<double>(dv[0]), static_cast<double>(dv[1]),
            static_cast<double>(dv[2]));
        if (!d.any_nonzero) {
            out("verdict: registers all zero -- AE produced nothing\r\n");
        } else if (n > 0.9f && n < 1.1f) {
            out("verdict: VALID unit quaternion -- AE works, use it\r\n");
        } else {
            out("verdict: non-zero but NOT a unit quaternion under the\r\n"
                "  documented Q14 scaling. The register contents do not mean\r\n"
                "  what rev 0.6 says they mean on this silicon (rev 0x7C vs\r\n"
                "  the 0x79 documented). Raw path stands.\r\n");
        }
        return;
    }

    if (argc >= 2 && !strcmp(argv[1], "forget")) {
        if (tetherOnly(out, "`imu forget` erases NVS")) return;
        say(out, "%s\r\n", robot::imuCalErase() ? "erased" : "erase failed");
        robot::g_imu_cal_from_nvs = false;
        return;
    }

    // Default: status. Every number here is the IMU sampler's latest sample
    // (imu_sampler.h), the one the bench loop and the policy use: this path
    // reads nothing from the part but its ID registers. Until 2026-11-25 it
    // ran dev->read() 51 times back to back to time the read, on the
    // housekeeping task -- the task that also runs the bench pose stream and
    // the track player (link_task.cpp houseTask, cli::poseTick). That held
    // the walking loop for ~115 ms at every per-step `imu` poll (#297, #259
    // Round 7). The timing is now `imu time`, refused while that loop plays.
    imu::Qmi8658Imu::Probe p;
    dev->probe(p);
    say(out, "driver   %s\r\n", dev->name());
    say(out, "who_am_i 0x%02X (expect 0x05)   rev 0x%02X   addr 0x%02X\r\n",
        p.who_am_i, p.revision, p.addr_found);

    imu::Sample s{};
    uint32_t age_ms = 0;
    const bool have = robot::peekImu(s, &age_ms) && s.valid;
    if (!have) {
        out("up       (no sample from the IMU sampler yet)\r\n");
    } else {
        say(out, "up       % .4f % .4f % .4f   (body z, yaw stripped = sim framezaxis at yaw 0)\r\n",
            static_cast<double>(s.up[0]), static_cast<double>(s.up[1]),
            static_cast<double>(s.up[2]));
        say(out, "gyro     % .4f % .4f % .4f rad/s\r\n",
            static_cast<double>(s.gyro[0]), static_cast<double>(s.gyro[1]),
            static_cast<double>(s.gyro[2]));
    }
    float b[3];
    dev->bias(b);
    say(out, "bias     % .5f % .5f % .5f rad/s%s\r\n",
        static_cast<double>(b[0]), static_cast<double>(b[1]),
        static_cast<double>(b[2]),
        robot::g_imu_cal_from_nvs ? "   (from NVS)"
                                  : "   *** NOT CALIBRATED: run `imu bias` ***");
    const imu::Mount& mt = dev->mount();
    say(out, "mount    % .4f % .4f % .4f % .4f%s\r\n",
        static_cast<double>(mt.w), static_cast<double>(mt.x),
        static_cast<double>(mt.y), static_cast<double>(mt.z),
        (mt.w == 1.0f && mt.x == 0.0f && mt.y == 0.0f && mt.z == 0.0f)
            ? "   (identity -- not yet measured on the robot)" : "");
    say(out, "levelled %s   accel-reject streak %d\r\n",
        dev->fusion().levelled() ? "yes" : "NO (gyro only)",
        dev->fusion().rejectStreak());
    if (dev->frozen()) out("*** FROZEN: it answers, but its numbers no longer change; counts as silent: `imu reinit` ***\r\n");

    // The filter's own state, so a mount argument can be settled by looking
    // rather than by reasoning about what the fusion "should" be doing.
    // projgrav is what the accelerometer sees in the BODY frame; `up` is its
    // transpose-partner. For a forward lean projgrav.x must go NEGATIVE and
    // up.x POSITIVE -- if they do not have opposite signs, the mount is wrong.
    // From the same sample as `up`, so the two always agree.
    if (have) {
        const float* q = s.quat;
        float pg[3];
        imu::projectedGravityFromQuaternion(q[0], q[1], q[2], q[3], pg);
        say(out, "quat     % .4f % .4f % .4f % .4f\r\n",
            static_cast<double>(q[0]), static_cast<double>(q[1]),
            static_cast<double>(q[2]), static_cast<double>(q[3]));
        say(out, "projgrav % .4f % .4f % .4f   (world +z in BODY frame)\r\n",
            static_cast<double>(pg[0]), static_cast<double>(pg[1]),
            static_cast<double>(pg[2]));
    }
    say(out, "sample   %lu ms old (the sampler's, %d ms period); `imu time` times the read\r\n",
        static_cast<unsigned long>(age_ms), robot::kImuPeriodMs);
}

// -- ntp -------------------------------------------------------------------
//
// The robot's wall clock (timesync.h): is it synced, to whom, how long ago,
// and by how much did the last reply move it. Logging is silenced after boot
// (app_main), so this line is the only place SNTP can be seen from -- and the
// thing to type after a flash before trusting a single `t_us` in a log.
void cmdNtp(Sink out, int argc, char**) {
    if (argc >= 2) { out("usage: ntp   (status only; server comes from DHCP)\r\n"); return; }
    robot::TimeStatus ts;
    robot::timeGetStatus(ts);
    if (!ts.started) {
        out("ntp: not started -- no DHCP lease yet (`wifi`)\r\n");
        return;
    }
    if (!ts.synced) {
        say(out, "ntp: UNSYNCED, waiting for a reply from `%s` / `%s`; "
                 "telemetry t_us = 0\r\n",
            ts.server0[0] ? ts.server0 : "(no DHCP server)", ts.server1);
        return;
    }
    const uint64_t s = ts.now_us / 1000000ull;
    const unsigned us = static_cast<unsigned>(ts.now_us % 1000000ull);
    // Broken down by hand: newlib's gmtime is fine but strftime drags in a
    // locale table, and this is one line.
    const uint64_t days = s / 86400ull;
    const unsigned sod = static_cast<unsigned>(s % 86400ull);
    // Civil-from-days (Howard Hinnant), valid for the years this robot lives.
    const int64_t z = static_cast<int64_t>(days) + 719468;
    const int64_t era = (z >= 0 ? z : z - 146096) / 146097;
    const unsigned doe = static_cast<unsigned>(z - era * 146097);
    const unsigned yoe = (doe - doe / 1460 + doe / 36524 - doe / 146096) / 365;
    const int64_t y = static_cast<int64_t>(yoe) + era * 400;
    const unsigned doy = doe - (365 * yoe + yoe / 4 - yoe / 100);
    const unsigned mp = (5 * doy + 2) / 153;
    const unsigned d = doy - (153 * mp + 2) / 5 + 1;
    const unsigned m = mp < 10 ? mp + 3 : mp - 9;
    say(out, "ntp: synced  %04lld-%02u-%02uT%02u:%02u:%02u.%06uZ  "
             "(t_us %llu)\r\n",
        static_cast<long long>(m <= 2 ? y + 1 : y), m, d, sod / 3600,
        (sod / 60) % 60, sod % 60, us,
        static_cast<unsigned long long>(ts.now_us));
    say(out, "  server `%s` (dhcp), fallback `%s`; %lu replies, last %lld s "
             "ago, moved the clock %ld ms\r\n",
        ts.server0[0] ? ts.server0 : "(none)", ts.server1,
        static_cast<unsigned long>(ts.syncs),
        static_cast<long long>(ts.since_sync_us / 1000000),
        static_cast<long>(ts.last_step_ms));
}

// -- wifi ------------------------------------------------------------------
//
// Provisioning and status for the UDP link (wifi_link.h). Credential writes
// are bench-only for the same reason `cal save` is: an NVS commit is a flash
// write, a flash write stalls both cores' cache, and a stalled control tick
// past 2x budget trips the torque release.
// `rec` -- the flight recorder (flight_rec.h, docs/flight-recorder.md).
void cmdRec(Sink out, int argc, char** argv) {
    // NVS writes stall the control tick (see `wifi clear`): armed, a change
    // applies in RAM only and says so.
    // Over Wi-Fi a change is RAM-only too: NVS writers stay tether-only.
    const bool save = robot::g_mode_request.load() == robot::Mode::kBench &&
                      !g_remote;
    const char* nosave = save ? ""
                         : g_remote ? " (Wi-Fi: NOT saved to NVS)"
                                    : " (armed: NOT saved to NVS)";
    if (argc >= 2 && !strcmp(argv[1], "off")) {
        robot::flight::event(flightrec::Ev::kRec, "rec off");
        robot::flight::setEnabled(false, save);
        say(out, "rec: off%s\r\n", nosave);
        return;
    }
    if (argc >= 2 && !strcmp(argv[1], "on")) {
        robot::flight::setEnabled(true, save);
        if (!robot::flight::enabled()) {
            out("rec: no collector address yet -- `rec <ip>[:port]`\r\n");
            return;
        }
        robot::flight::event(flightrec::Ev::kRec, "rec on");
        say(out, "rec: on%s\r\n", nosave);
        return;
    }
    if (argc >= 3 && !strcmp(argv[1], "idle")) {
        robot::flight::setIdleHz(static_cast<int>(num(argv[2], 0)), save);
        robot::flight::Status st;
        robot::flight::getStatus(st);
        say(out, "rec: idle sample %d Hz while benched and not streaming%s\r\n",
            st.idle_hz, nosave);
        return;
    }
    if (argc >= 2 && strcmp(argv[1], "status") != 0) {
        unsigned a = 0, b = 0, c = 0, d = 0, port = flightrec::kDefaultPort;
        const int got = sscanf(argv[1], "%u.%u.%u.%u:%u", &a, &b, &c, &d, &port);
        if (got < 4 || a > 255 || b > 255 || c > 255 || d > 255 || port == 0 ||
            port > 65535) {
            out("usage: rec [status] | rec <a.b.c.d>[:port] | rec on | rec off | "
                "rec idle <hz>\r\n");
            return;
        }
        const uint32_t ip = (a << 24) | (b << 16) | (c << 8) | d;
        robot::flight::configure(ip, static_cast<uint16_t>(port), save);
        char msg[48];
        snprintf(msg, sizeof msg, "rec -> %u.%u.%u.%u:%u", a, b, c, d, port);
        robot::flight::event(flightrec::Ev::kRec, msg);
        say(out, "rec: on -> %u.%u.%u.%u:%u%s\r\n", a, b, c, d, port, nosave);
        return;
    }
    robot::flight::Status st;
    robot::flight::getStatus(st);
    say(out, "rec %s -> %lu.%lu.%lu.%lu:%u  wifi %s  utc %s  boot %08lx\r\n",
        st.enabled ? "ON" : "off", static_cast<unsigned long>(st.ip >> 24),
        static_cast<unsigned long>((st.ip >> 16) & 0xFF),
        static_cast<unsigned long>((st.ip >> 8) & 0xFF),
        static_cast<unsigned long>(st.ip & 0xFF), static_cast<unsigned>(st.port),
        st.wifi ? "up" : "DOWN", st.utc ? "synced" : "NOT synced",
        static_cast<unsigned long>(st.boot_id));
    say(out, "  records ctrl %lu  bench %lu  idle %lu  events %lu  (seq %lu)\r\n",
        static_cast<unsigned long>(st.ctrl_records), static_cast<unsigned long>(st.bench_records),
        static_cast<unsigned long>(st.idle_records), static_cast<unsigned long>(st.events),
        static_cast<unsigned long>(st.seq));
    say(out, "  sent %lu  dropped: ring %lu  net %lu  wrong-task %lu\r\n",
        static_cast<unsigned long>(st.sent), static_cast<unsigned long>(st.drop_ring),
        static_cast<unsigned long>(st.drop_net), static_cast<unsigned long>(st.drop_task));
    say(out, "  push cost max: ctrl %lu us  house %lu us;  bench read last %lu max %lu us "
        "(%lu reads, %lu backoffs)\r\n",
        static_cast<unsigned long>(st.max_push_ctrl_us),
        static_cast<unsigned long>(st.max_push_house_us),
        static_cast<unsigned long>(st.bench_read_us),
        static_cast<unsigned long>(st.bench_read_max_us),
        static_cast<unsigned long>(st.bench_reads),
        static_cast<unsigned long>(st.bench_backoffs));
    say(out, "  idle sample %d Hz;  free heap %lu B;  housekeeping stack free %lu B\r\n",
        st.idle_hz, static_cast<unsigned long>(heap_caps_get_free_size(MALLOC_CAP_8BIT)),
        static_cast<unsigned long>(uxTaskGetStackHighWaterMark(nullptr)));
}

void cmdWifi(Sink out, int argc, char** argv) {
    if (argc >= 2 && tetherOnly(out, "`wifi` credentials live in NVS")) return;
    if (argc >= 2 && !strcmp(argv[1], "clear")) {
        if (robot::g_mode_request.load() != robot::Mode::kBench) {
            out("busy: NVS writes stall the control tick -- `bench` first\r\n");
            return;
        }
        say(out, "%s\r\n", robot::wifiCredsErase()
                               ? "credentials erased (radio stays up until "
                                 "reboot)"
                               : "erase failed");
        return;
    }
    if (argc >= 3) {
        if (robot::g_mode_request.load() != robot::Mode::kBench) {
            out("busy: NVS writes stall the control tick -- `bench` first\r\n");
            return;
        }
        if (!robot::wifiCredsSave(argv[1], argv[2])) {
            out("NVS save failed\r\n");
            return;
        }
        say(out, "saved; joining `%s` ...\r\n", argv[1]);
        if (!robot::wifiApply(argv[1], argv[2])) {
            out("driver not up -- credentials stored, reboot to join\r\n");
        }
        return;
    }
    if (argc >= 2) {
        out("usage: wifi | wifi <ssid> <psk> | wifi clear   (no spaces in "
            "either)\r\n");
        return;
    }

    robot::WifiStatus w;
    robot::wifiGetStatus(w);
    if (!w.driver_up) { out("wifi: driver not up (init failed at boot)\r\n"); return; }
    if (!w.have_creds) {
        out("wifi: no credentials -- `wifi <ssid> <psk>` (bench mode)\r\n");
        return;
    }
    say(out, "wifi: %s `%s`", w.connected ? "CONNECTED to" : "joining", w.ssid);
    if (w.connected) {
        say(out, "  ip %lu.%lu.%lu.%lu  rssi %d dBm",
            static_cast<unsigned long>((w.ip >> 24) & 0xFF),
            static_cast<unsigned long>((w.ip >> 16) & 0xFF),
            static_cast<unsigned long>((w.ip >> 8) & 0xFF),
            static_cast<unsigned long>(w.ip & 0xFF), w.rssi);
    }
    out("\r\n");
    // tlm tx counts both lengths; `pose` is how many were the 40 B mirror-mode
    // frame, and whether the current commander is asking for it (FLAG_POSE).
    // The bench check in docs/mirror-mode.md reads this line: with mirror
    // OFF the pose count must not move.
    say(out, "  cmd rx %lu  bad %lu  tlm tx %lu (pose %lu, %s)  disconnects %lu\r\n",
        static_cast<unsigned long>(w.rx_frames),
        static_cast<unsigned long>(w.rx_bad),
        static_cast<unsigned long>(w.tx_tlm),
        static_cast<unsigned long>(w.tx_tlm_ext),
        w.pose_wanted ? "asked" : "not asked",
        static_cast<unsigned long>(w.disconnects));
    if (w.peer_ip) {
        say(out, "  commander %lu.%lu.%lu.%lu\r\n",
            static_cast<unsigned long>((w.peer_ip >> 24) & 0xFF),
            static_cast<unsigned long>((w.peer_ip >> 16) & 0xFF),
            static_cast<unsigned long>((w.peer_ip >> 8) & 0xFF),
            static_cast<unsigned long>(w.peer_ip & 0xFF));
    } else {
        out("  commander: none yet (nothing received on 4210)\r\n");
    }
}

// `tether` -- the UART0 link: whether a commander is on it (the Pi on the
// header, issue #395) and its frame counts. With one, the tether beacons it
// at 10 Hz in every mode, with the blocks its last frame asked for.
void cmdTether(Sink out) {
    robot::TetherStatus t;
    robot::tetherGetStatus(t);
    if (!t.commander) {
        out("tether: no commander (no command frame on UART0 since boot): "
            "the 31 B beacon while armed only\r\n");
    } else {
        say(out, "tether: commander, asks%s%s%s%s\r\n", t.pose ? " pose" : "",
            t.att ? " att" : "", t.pwr ? " pwr" : "",
            (t.pose || t.att || t.pwr) ? "" : " nothing");
    }
    say(out, "  cmd rx %lu  bad %lu  tlm tx %lu (pose %lu)\r\n",
        static_cast<unsigned long>(t.rx_frames),
        static_cast<unsigned long>(t.rx_bad),
        static_cast<unsigned long>(t.tx_tlm),
        static_cast<unsigned long>(t.tx_tlm_ext));
}

// `wcli` -- the authenticated Wi-Fi CLI (wifi_cli.h, docs/wifi-cli.md).
// Status anywhere; the key and the session are managed from the TETHER only.
void cmdWcli(Sink out, int argc, char** argv) {
    if (argc >= 2) {
        if (tetherOnly(out, "`wcli key` manages the Wi-Fi CLI key itself")) return;
        if (!strcmp(argv[1], "drop") && argc == 2) {
            robot::wcliDropSession();
            out("wcli: session dropped (the client must pair again)\r\n");
            return;
        }
        if (!strcmp(argv[1], "key") && argc == 3) {
            // NVS write: bench only, like every other NVS writer here.
            if (robot::g_mode_request.load() != robot::Mode::kBench) {
                out("busy: NVS writes stall the control tick -- `bench` first\r\n");
                return;
            }
            if (!strcmp(argv[2], "clear")) {
                out(robot::wcliKeyClear()
                        ? "wcli: key erased -- the Wi-Fi CLI is off\r\n"
                        : "wcli: erase FAILED\r\n");
                return;
            }
            char fp[9] = {};
            // The key itself is never printed, here or anywhere.
            if (!robot::wcliKeySet(argv[2], fp)) {
                out("wcli: key must be 64 hex digits (32 bytes) -- or NVS "
                    "failed; nothing changed\r\n");
                return;
            }
            say(out, "wcli: key stored in NVS, fingerprint %s -- any session "
                "dropped\r\n", fp);
            return;
        }
        out("usage: wcli | wcli key <64 hex> | wcli key clear | wcli drop   "
            "(tether, bench)\r\n");
        return;
    }
    robot::WcliStatus w;
    robot::wcliGetStatus(w);
    if (!w.have_key) {
        say(out, "wcli: no key -- the Wi-Fi CLI is off (`wcli key <64 hex>` on "
            "the tether; tools/wcli.py --keygen)  port %u\r\n",
            static_cast<unsigned>(wcli::kPort));
        return;
    }
    say(out, "wcli: key %s  port %u  ", w.fingerprint,
        static_cast<unsigned>(wcli::kPort));
    if (w.session) {
        say(out, "session %lu.%lu.%lu.%lu:%u  seq %lu (%s)  heard %lu ms ago\r\n",
            static_cast<unsigned long>(w.peer_ip >> 24),
            static_cast<unsigned long>((w.peer_ip >> 16) & 0xFF),
            static_cast<unsigned long>((w.peer_ip >> 8) & 0xFF),
            static_cast<unsigned long>(w.peer_ip & 0xFF),
            static_cast<unsigned>(w.peer_port), static_cast<unsigned long>(w.last_seq),
            w.state == 1 ? "queued" : w.state == 2 ? "running" : w.state == 3 ? "done"
            : w.state == 4 ? "cancelled" : "none",
            static_cast<unsigned long>(w.heard_ms_ago));
    } else {
        out("no session\r\n");
    }
    say(out, "  rx ok %lu  bad %lu  stale %lu  wrong-peer %lu  replays %lu\r\n",
        static_cast<unsigned long>(w.rx_ok), static_cast<unsigned long>(w.rx_bad),
        static_cast<unsigned long>(w.rx_stale),
        static_cast<unsigned long>(w.rx_wrong_peer),
        static_cast<unsigned long>(w.replays));
    say(out, "  sessions %lu  cmds %lu  busy %lu  out %lu (oldest held %lu, lost %lu)\r\n",
        static_cast<unsigned long>(w.sessions), static_cast<unsigned long>(w.cmds),
        static_cast<unsigned long>(w.busy), static_cast<unsigned long>(w.out_next),
        static_cast<unsigned long>(w.oldest),
        static_cast<unsigned long>(w.lost_chunks));
}

void banner(Sink out) {
    out("\r\nbimo firmware v1 -- bench mode (nothing moves until `run`)\r\n");
    out("  scan                 ping IDs 0-253, report position/voltage/faults\r\n");
    out("  ping [id]            no id = every bus servo against the fitted set\r\n");
    out("  id <old> <new>       assign a servo ID (EEPROM, one servo on the bus)\r\n");
    out("  pos <id>             position, speed, load, voltage, temp, faults\r\n");
    out("  move <id> <ticks> [ms] [steps/s]   2048 == middle, 4096 ticks/rev\r\n");
    out("  pose <17 ticks, id 1..17 | 10 ticks, policy order> [s<ms>|t<ms>|steps/s]\r\n"
        "                       default = SMOOTH min-jerk (auto duration); s<ms> sets it,\r\n"
        "                       tokens h<pct> a<acc> b<ticks> i<ms> B<L|R>; t<ms> unison; N = const speed\r\n"
        "                       B<L|R> = stance leg: IMU roll PI on its ankle+hip roll, holds after\r\n"
        "                       the move, ends at the next command (17-target form, smooth only)\r\n"
        "                       S<L|R> = stance-hip trim through the lift (raise/swing), S<L|R>h = hold\r\n"
        "                       (lowering); the next pose without S fades it (`trim`)\r\n");
    out("  balance [set <kp> <ki> <ankle> <hip> [clamp_deg] [abort_deg]|default|off|log]\r\n"
        "                       stance-leg roll balance: gains, live state, correction, log\r\n");
    out("  trim policy [on|off] the trim on the policy's gait clock (armed runs, from the next arm)\r\n");
    out("  trim [off|set <kp> <ki> [lim] [tlim] [fade_s] [abort]|set default|T <L|R> <deg>|T clear]\r\n"
        "                       stance-hip trim through the lift (pose ... S<L|R> / S<L|R>h); T in deg,\r\n"
        "                       hike convention (+ lifts the other hip), same sign both sides\r\n");
    out("  track [add <f> ..x4|play [lead_ms] [notrim]|stop|halt|clear|rest <ms>|steps]\r\n"
        "                       gait track: 12-leg keyframes (42 hex) appended while playing; the phase\r\n"
        "                       drives the trim; stop = at the next step end, then rest; halt = freeze\r\n");
    out("  liftgate [set <lvl_deg> <rate_deg_s> <dwell_ms> <timeout_ms>|on|off]\r\n"
        "                       the track's lift gate: before a gate-flagged lift-off the body must be level\r\n"
        "                       (vs its settled double support) and quiet, else the clock waits; counters\r\n");
    out("  reg <id> <addr> [1|2]  READ a servo register (PID 21-23, deadzone 26/27, acc 41)\r\n");
    out("  gains [id [P D]]     position-loop P/D (21/22): check all vs expected,\r\n"
        "                       read one, or write one (torque OFF, EEPROM, verified)\r\n");
    out("  home [force] [steps/s]   every joint to the home pose (the stand, arms folded),\r\n");
    out("                       then torque RELEASED (friction holds) -- works after a fall;\r\n"
        "                       refused if a leg reads too far from home (force: go anyway)\r\n");
    out("  release [id] | torque [id]   no id = broadcast\r\n");
    out("  middle <id>          latch the current angle as 2048, torque off\r\n");
    out("  volt                 pack voltage: the INA219, then off the servos\r\n");
    out("  batt [reset|pack on|off]  pack guard state; reset after a pack swap;\r\n"
        "                       pack off: guard on the servos only (until reboot)\r\n");
    out("  cal [show|zero|dir|set|fit|migrate|save|load|reset]   zero, dir, fitted (NVS)\r\n");
    out("  shape [hz]           C2 command-shaping pole; 0 = off (raw/jerky)\r\n");
    out("  limit [off|on|vmax [amax [jmax]]]  per-joint motion limiter (deg/s, /s^2, /s^3)\r\n");
    out("  standclock [run|freeze|coast [ph]]  gait clock at a stand (coast: hold at ph)\r\n");
    out("  obsfreeze [none|up|gyro|imu|dq|gain=k]  bench: freeze/scale policy-obs parts\r\n");
    out("  run [force] [stub force] | bench  hand the bus to / take it back from the loop; run is\r\n"
        "                       refused if a leg reads too far from home (force: skip that check),\r\n"
        "                       or without an IMU (stub force: a bench board, this arm only)\r\n");
    out("  flail [on|off|stopgrace <ms>]  armed-loop flail guard: limits, holds since boot\r\n");
    out("  heading [on|off|k x] IMU heading hold while walking (on at boot)\r\n");
    if constexpr (walkref::kFitted) {
        out("  walkref [time|zero on|off]  the walking reference: status, tick time, without the policy\r\n");
    }
    out("  imu [scan|raw [n]|ring [ms]|avg [on|off]|gscale [x y z]|reinit|bias|mount|forget|time]\r\n");
    out("  imu bias online [on|off|save]  the gyro bias learned at stand-still (on at boot; save = NVS)\r\n");
    out("  wifi [<ssid> <psk>|clear]   UDP link status / credentials (NVS)\r\n");
    out("  tether               UART0 link status: its commander and frame counts\r\n");
    out("  wcli [key <64 hex>|key clear|drop]   Wi-Fi CLI status / key (NVS, tether)\r\n");
    out("  ntp                  wall clock: SNTP sync state (server from DHCP)\r\n");
    out("  rec [status|<ip>[:port]|on|off|idle <hz>]   flight recorder -> UDP collector\r\n");
    out("  stat                 tick timing and fault counters\r\n");
#if BIMO_LEG_ODOM
    out("  stat odom [reset|time|tether on|off]   the leg odometry: pose, held ticks, cost; zero it; time one\r\n"
        "                      tick; its pose to the UART commander too\r\n");
#endif
    out("  nettime [n]          time the policy forward pass every way this image\r\n"
        "                       can run it (benched; n passes, default 20)\r\n");
    out("  obsdump [on|off|once]   stream the policy's observation as CSV\r\n");
#if BIMO_POWER_LITE
    out("  rail [on|off|clear|panic]   the power-lite servo rail: status; power it for bench\r\n"
        "                       work (on, off: also over Wi-Fi); a stuck-rail fault and\r\n"
        "                       the fail-safe's bench check (clear, panic: tether only)\r\n");
#endif
}

bool bootGainCheck(Sink out) {
    scsbus::Bus* bus = claimBus(out);
    const bool ok = bus && checkGains(bus, out, false);
    // Say so on the beacon before anybody tries: the BENCH diag carries the
    // verdict an arm would get right now (every arm re-reads regardless).
    if (!ok) {
        robot::g_arm_result.store(
            static_cast<uint8_t>(linkproto::ArmResult::kRefusedGains));
    }
    return ok;
}

bool bootCalCheck(Sink out) {
    if (saySeamFaults(out, robot::calibration()) == 0) return true;
    robot::g_arm_result.store(
        static_cast<uint8_t>(linkproto::ArmResult::kRefusedNoCal));
    return false;
}

void linkMode(bool run, Sink out) {
    out(run ? "link: arm -> " : "link: disarm -> ");
    cmdMode(out, run);
}

void linkHome(Sink out) {
    out("link: reset servos -> ");
    // The move needs the bus, and the CLI only owns the bus while the loop is
    // benched -- so end the run first. This is a disarm in every respect,
    // including that re-arming afterwards is a fresh, deliberate ARM edge.
    robot::g_mode_request.store(robot::Mode::kBench);
    // ctrl hands the bus back on its next tick (20 ms). Wait for it rather
    // than failing the operator's request into claimBus's "busy:".
    for (int i = 0; i < 40 && robot::g_ctrl_owns_bus.load(); ++i) {
        vTaskDelay(pdMS_TO_TICKS(5));
    }
    // Publish the VERDICT, not the intention. This atomic is the only way the
    // outcome reaches an operator who is holding a laptop and not a tether,
    // and a reset that quietly did nothing -- no calibration, a latched pack,
    // a servo that did not answer -- must say which, or it looks exactly like
    // a dead button.
#if BIMO_POWER_LITE
    const linkproto::ArmResult r = homePowered(out, kHomeStepsPerSec);
    robot::g_arm_result.store(static_cast<uint8_t>(r));
    // As cmdHome: a refused home recovers nothing.
    if (r == linkproto::ArmResult::kHomePending) fallClear("wireless home");
#else
    fallClear("wireless home");    // the wireless form of a typed `home`
    robot::g_arm_result.store(
        static_cast<uint8_t>(homePowered(out, kHomeStepsPerSec)));
#endif
}

void execute(const char* line, Sink out, bool remote) {
    // Scoped to this one line, whichever way it returns.
    struct RemoteScope {
        explicit RemoteScope(bool r) { g_remote = r; }
        ~RemoteScope() { g_remote = false; }
        RemoteScope(const RemoteScope&) = delete;
        RemoteScope& operator=(const RemoteScope&) = delete;
    } scope(remote);
    char buf[linkproto::kMaxCliLine + 1];
    strncpy(buf, line, sizeof buf - 1);
    buf[sizeof buf - 1] = 0;
    // 40 tokens: `pose` + 17 targets + mode + up to a dozen tuning tokens
    // (h/a/b/i/f/z/T), with room to spare. It was 13 until 2026-09-03, which
    // silently dropped every tuning token after the first -- three "A/B/C"
    // bench comparisons were run on identical settings before this was found.
    char* argv[40];
    const int argc = split(buf, argv, 40);
    if (argc == 0) return;
    const char* c = argv[0];
    if (benchLoopRefuses(out, line, c)) return;

#if BIMO_POWER_LITE
    if (!strcmp(c, "rail")) {
        cmdRail(out, argc, argv);
        return;
    }
#endif
#if BIMO_LEG_ODOM
    if (!strcmp(c, "stat") && argc >= 2 && !strcmp(argv[1], "odom")) {
        cmdStatOdom(out, argc, argv);
        return;
    }
#endif
    if constexpr (walkref::kFitted) {
        if (!strcmp(c, "walkref")) {
            cmdWalkref(out, argc, argv);
            return;
        }
    }

    if (!strcmp(c, "help") || !strcmp(c, "?")) banner(out);
    else if (!strcmp(c, "scan")) cmdScan(out);
    else if (!strcmp(c, "ping")) cmdPing(out, argc, argv);
    else if (!strcmp(c, "id")) cmdId(out, argc, argv);
    else if (!strcmp(c, "pos")) cmdPos(out, argc, argv);
    else if (!strcmp(c, "move")) cmdMove(out, argc, argv);
    else if (!strcmp(c, "release")) cmdTorque(out, argc, argv, false);
    else if (!strcmp(c, "torque")) cmdTorque(out, argc, argv, true);
    else if (!strcmp(c, "middle")) cmdMiddle(out, argc, argv);
    else if (!strcmp(c, "pose")) cmdPose(out, argc, argv);
    else if (!strcmp(c, "balance")) cmdBalance(out, argc, argv);
    else if (!strcmp(c, "trim")) cmdTrim(out, argc, argv);
    else if (!strcmp(c, "track")) cmdTrack(out, argc, argv);
    else if (!strcmp(c, "liftgate")) cmdLiftgate(out, argc, argv);
    else if (!strcmp(c, "reg")) cmdReg(out, argc, argv);
    else if (!strcmp(c, "sread")) cmdSread(out, argc, argv);
    else if (!strcmp(c, "stepresp")) cmdStepResp(out, argc, argv);
    else if (!strcmp(c, "regw")) cmdRegw(out, argc, argv);
    else if (!strcmp(c, "servocfg")) cmdServocfg(out, argc, argv);
    else if (!strcmp(c, "gains")) cmdGains(out, argc, argv);
    else if (!strcmp(c, "trace")) traceDump(out);
    else if (!strcmp(c, "home")) cmdHome(out, argc, argv);
    else if (!strcmp(c, "shape")) cmdShape(out, argc, argv);
    else if (!strcmp(c, "limit")) cmdLimit(out, argc, argv);
    else if (!strcmp(c, "standclock")) cmdStandClock(out, argc, argv);
    else if (!strcmp(c, "obsfreeze")) cmdObsFreeze(out, argc, argv);
    else if (!strcmp(c, "volt")) cmdVolt(out);
    else if (!strcmp(c, "batt")) cmdBatt(out, argc, argv);
    else if (!strcmp(c, "run")) cmdRun(out, argc, argv);
    else if (!strcmp(c, "bench")) cmdMode(out, false);
    else if (!strcmp(c, "cal")) cmdCal(out, argc, argv);
    else if (!strcmp(c, "imu")) cmdImu(out, argc, argv);
    else if (!strcmp(c, "bno")) cmdBno(out, argc, argv);
    else if (!strcmp(c, "stream")) { if (!fallLocked(out)) cmdStream(out, argc, argv); }
    else if (!strcmp(c, "fall")) cmdFall(out, argc, argv);
    else if (!strcmp(c, "flail")) cmdFlail(out, argc, argv);
    else if (!strcmp(c, "heading")) cmdHeading(out, argc, argv);
    else if (!strcmp(c, "sweep")) cmdSweep(out, argc, argv);
    else if (!strcmp(c, "wifi")) cmdWifi(out, argc, argv);
    else if (!strcmp(c, "wcli")) cmdWcli(out, argc, argv);
    else if (!strcmp(c, "tether")) cmdTether(out);
    else if (!strcmp(c, "ntp")) cmdNtp(out, argc, argv);
    else if (!strcmp(c, "rec")) cmdRec(out, argc, argv);
    else if (!strcmp(c, "stat")) cmdStat(out);
    else if (!strcmp(c, "nettime")) robot::netTime(out, argc >= 2 ? atoi(argv[1]) : 20);
    else if (!strcmp(c, "obsdump")) cmdObsDump(out, argc, argv);
    else out("? (try `help`)\r\n");
}

}  // namespace cli
