// The only state that crosses cores, and the rules for touching it.
//
// firmware-design section 4: every shared datum goes through a FreeRTOS queue
// or an atomic, there are no mutexes in the control path, and every shared
// object has exactly one writer.
#pragma once
#include <atomic>

#include "battguard/guard.h"
#include "imu/qmi8658.h"
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "linkproto/protocol.h"
#include "obs/actuation.h"
#include "obs/obs_spec.h"
#include "joint_pose.h"
#include "obs_dump.h"
#include "scsbus/bus.h"

namespace robot {

// -- who owns the servo bus ------------------------------------------------
// The bring-up CLI runs on core 0 but needs the bus, which core 1 owns during
// a run. Rather than a mutex in the control path, the bus has a single owner
// selected by a mode that only ever changes between ticks:
//
//   kBench  ctrl does nothing but service its watchdog; the CLI drives the bus
//   kRun    ctrl owns the bus; CLI bus commands are refused
//
// Boot state is kBench, so a freshly powered board never moves on its own.
enum class Mode : uint8_t { kBench = 0, kRun };

// Written by the CLI (core 0), read by ctrl (core 1) -- plus ONE write from
// ctrl itself: the fall latch stores kBench when it trips (ctrl_task.cpp),
// because a fall must end the run without waiting on core 0. That write only
// ever moves the mode TOWARD bench, so the bus-ownership rule holds: the CLI
// still waits for g_ctrl_owns_bus to go false before touching the bus.
extern std::atomic<Mode> g_mode_request;
// Written by ctrl only. The CLI must see BOTH kBench requested and this false
// before it touches the bus.
extern std::atomic<bool> g_ctrl_owns_bus;

// -- link arm/disarm requests (core 1 -> core 0) ---------------------------
// ctrl runs linkproto::ArmLatch over every frame it drains, in BOTH modes,
// and publishes each ARM edge here; the housekeeping task turns it into the
// same cmdMode() call the tethered `run`/`bench` make. The mode therefore
// keeps its single writer, and -- because housekeeping only looks between
// CLI lines -- a WiFi arm can never land in the middle of a bench-mode bus
// command. A counter plus a level rather than a request flag, so that each
// atomic also has exactly one writer: ctrl bumps, housekeeping remembers
// what it has consumed.
extern std::atomic<uint32_t> g_link_arm_edges;
extern std::atomic<bool> g_link_arm_level;     // valid once edges > 0

// -- link "reset the servos" requests (core 1 -> core 0) -------------------
// The kFlagHome rising edge, published the same way and for the same reason:
// ctrl sees every frame, but the move itself is a BENCH-mode bus transaction
// (cli.cpp cmdHome) that takes most of a second, and only the housekeeping
// task may run one. So ctrl counts edges here and housekeeping does the work
// -- benching the loop first, waiting for the handover, then homing.
//
// A counter and no level: unlike ARM this is one-sided (there is no
// "un-home"), so there is nothing for a level to say.
extern std::atomic<uint32_t> g_link_home_edges;

// -- armed-loop falls (core 1 -> core 0) ------------------------------------
// ctrl's fall latch (fallguard::Detector, Motion::kPolicy) disarms the loop to
// bench; the pick-up recovery is the BENCH Detector's (cli.cpp fallTick), so
// the fall is handed over here: ctrl stores the tilt it latched at, then bumps
// the counter; the bench loop latches its own Detector on a new count and the
// same pick-up rule homes the robot. One writer each side, like the edges above.
extern std::atomic<uint32_t> g_armed_falls;
extern std::atomic<float> g_armed_fall_tilt_deg;
extern std::atomic<uint32_t> g_armed_fall_imu_ms;   // the IMU's silence then; imu::lost: that ended the run, no tilt

// -- a get-up's milestones (getup::kFitted builds) --------------------------
// ctrl stores a getup::Event, or kGetupRefused for an arm that did not find the robot lying as a
// trained start does, then bumps the counter; the bench loop (cli.cpp fallTick) logs it.
constexpr uint8_t kGetupRefused = 0xFF;
extern std::atomic<uint32_t> g_getup_notes;
extern std::atomic<uint8_t> g_getup_note;
extern std::atomic<float> g_getup_off_deg;
extern std::atomic<int> g_getup_joints_off;      // joints off their goals (getup::Player::track)

// -- the walking reference (walkref::kFitted builds) ------------------------
// ctrl stores what the reference did this tick; the CLI's `walkref` prints it. zero_action goes the other
// way: the policy's correction left out, the reference alone (a bench check; off at boot).
constexpr uint8_t kWalkRefShoulders = 1, kWalkRefLegs = 2, kWalkRefHolding = 4;
struct WalkRefStatus {
    std::atomic<uint16_t> flags{0};      // walkref::kFlag*
    std::atomic<uint8_t> inputs{0};      // kWalkRef*: the shoulders and the legs were used; the start hold
    std::atomic<float> h{0.0f};          // the wall reaction's level, 0..1
    std::atomic<float> rock_hat{0.0f};   // rad, the stand calibration's estimate
    std::atomic<float> rock{0.0f};       // rad, what it measured this tick
    std::atomic<float> shoulder[2]{};    // rad, L and R off their slow baseline (a wall: 0.0061)
    std::atomic<uint32_t> us{0};         // the tick's time
    std::atomic<bool> zero_action{false};
};
extern WalkRefStatus g_walkref;

// -- armed-loop HOLDS: the flail guard and the soft operator stop -----------
// ctrl's flail guard (components/flailguard) -- or a soft operator stop
// (linkproto::kFlagStop without kFlagEstop) -- stops the policy, freezes every
// fitted servo at its present position with torque ON, and disarms the loop to
// bench WITHOUT the usual torque release (ctrl_task.cpp g_hold_on_bench). The
// hold is handed to the bench loop here, the same way a fall is: ctrl stores what
// tripped, then bumps the counter; the bench loop (cli.cpp flailTick) logs it
// and, once the robot is upright and still, homes it (ends released).
// g_armed_hold_trip is a flailguard::Trip, or kHoldTripOperator for a soft
// stop; g_armed_hold_joint is the policy joint for a pose trip, else -1;
// g_armed_hold_torque is whether torque was on to hold (false: it was already
// limp -- RELAX, ESTOP, a pack latch -- so there is nothing to home from).
constexpr uint8_t kHoldTripOperator = 0xFF;
extern std::atomic<uint32_t> g_armed_holds;
extern std::atomic<uint8_t> g_armed_hold_trip;
extern std::atomic<float> g_armed_hold_value;
extern std::atomic<int> g_armed_hold_joint;
extern std::atomic<bool> g_armed_hold_torque;
// A flail trip during a walk that was RECOVERED instead of held (flailguard.h
// WalkRecovery): ctrl stores the criterion and its value, then bumps the
// counter; the bench loop (cli.cpp flailTick) logs it. The run goes on.
extern std::atomic<uint32_t> g_flail_walk_recovers;
extern std::atomic<uint8_t> g_flail_walk_trip;
extern std::atomic<float> g_flail_walk_value;
// `heading on|off|k <gain>` (CLI writes, ctrl reads every tick): the IMU heading loop around
// the walking policy (flailguard/heading_hold.h). On at boot. ctrl publishes its last heading
// error (rad) and turn correction (rad/s) for the status line.
extern std::atomic<bool> g_heading_on;
extern std::atomic<float> g_heading_k;
extern std::atomic<float> g_heading_err;
extern std::atomic<float> g_heading_corr;
// `flail on|off` (CLI writes, ctrl reads every tick). On at boot.
extern std::atomic<bool> g_flail_on;
// `flail stopgrace <ms>` (CLI writes, ctrl reads every tick): how long after a walk command ends the
// pose criterion waits for the coasting gait clock (flailguard.h). 0 (off) at every boot.
extern std::atomic<uint32_t> g_flail_stop_grace_ms;
// `trim policy on|off` (#297 B2; CLI writes, ctrl reads at arm and every tick): the stance trim on the
// policy's gait clock (balance::TrimDriver from gaitplay::supportFromPhase), after the shaper and the
// takeover ramp, before the limiter -- what sim/trim_kernel.py adds in training (walker_env / env_mjx
// stance_trim). Off at boot. The gains and the learned T are copied in at `trim policy on` and taken
// at each arm; ctrl publishes T, the hike and the state back for `trim`.
extern std::atomic<bool> g_ptrim_on;
// The IMU's online stand-still gyro bias (imu::StillBias in the driver): `imu bias online on|off` (CLI writes;
// on at boot), and whether nothing commands motion right now (housekeeping writes every loop: no pose stream,
// no track, not armed). The IMU task reads both.
extern std::atomic<bool> g_imu_bias_online;
extern std::atomic<bool> g_imu_bias_allow;
extern std::atomic<float> g_ptrim_kp, g_ptrim_ki;
extern std::atomic<float> g_ptrim_tl, g_ptrim_tr;     // rad, hike convention (ctrl writes back)
extern std::atomic<float> g_ptrim_hike;               // rad
extern std::atomic<uint8_t> g_ptrim_state;            // balance::TrimState
extern std::atomic<char> g_ptrim_side;

// -- operator stops (the link producers -> ctrl and housekeeping) -----------
// A kFlagStop frame (tools/estop.py) is OUT OF BAND: the producer that decodes
// it (wifi_link.cpp, link_task.cpp) never puts it in g_cmd_mailbox -- so no
// latch or watchdog ever sees it -- and counts it here instead: g_op_estops
// first when it also carries kFlagEstop (a HARD stop), then g_op_stops. Two
// producers, so fetch_add (an atomic RMW is safe with several writers); each
// consumer remembers what it has seen. Read g_op_stops FIRST, then
// g_op_estops: a hard stop is counted in g_op_estops before g_op_stops moves,
// so a reader that sees the stop also sees that it was hard.
//   ctrl, armed: hard -> torque off now, disarm; soft -> hold + disarm (above).
//   ctrl, benched: forgets them every tick (a stop is not stored up for the
//     next arm).
//   housekeeping, benched (CLI owns the bus): stops any bench motion; hard
//     also releases torque. Always: one flight-recorder event per burst.
extern std::atomic<uint32_t> g_op_stops;
extern std::atomic<uint32_t> g_op_estops;
// The producers' half: true (and counted) when `cmd` is an operator stop, in
// which case the caller must NOT forward it to g_cmd_mailbox.
bool takeOperatorStop(const linkproto::Command& cmd);

// -- why the loop is (not) armed (core 0 -> the WiFi beacon) ---------------
// cmdMode() is the ONE place that decides a mode request, and until 2026-08-30
// its refusal only reached the UART sink: over WiFi the robot simply stayed
// BENCH and the operator learned nothing (that day, six seconds of ARM frames
// were diagnosed only by plugging the tether). cmdMode records its verdict
// here and wifi_link.cpp puts it in the BENCH beacon.
//
// Writers: cmdMode on the housekeeping task -- a typed `run`/`bench` arrives
// through cli::execute() and a wireless ARM edge through cli::linkMode(),
// both from that one loop -- plus ctrl's fall latch, which stores
// kDisarmedFall when a fall ends the run (ctrl_task.cpp) so the beacon says
// WHY the robot is benched. The reader is a 10 Hz human-facing beacon, so it
// follows the TelemetrySnapshot rule.
extern std::atomic<uint8_t> g_arm_result;      // a linkproto::ArmResult

// -- command shaping pole (core 0 -> core 1) --------------------------------
// Written by the CLI (`shape <hz>`), read by ctrl every tick. The C2 command
// shaper's pole in Hz; 0 disables shaping (raw targets, max-speed slew --
// the pre-shaper behaviour, kept as a bench A/B and an escape hatch). Live-
// tunable: changing the pole mid-run is continuous because the shaper's state
// carries over; only the gain changes.
extern std::atomic<float> g_shape_hz;
// -- motion limiter (core 0 -> core 1) -------------------------------------
// Written by the CLI (`limit`), read by ctrl every tick: obs::MotionLimiter's
// vmax (deg/s), amax (deg/s^2) and jmax (deg/s^3, 0 = no jerk limit). Off
// when vmax or amax is 0 -- the boot state, until the limits are tuned on
// the robot. Three independent atomics: the CLI writes vmax LAST (`limit
// off` writes only vmax = 0), so a tick that reads mid-update sees the old
// limits or a valid mix of old and new, never an enable with half a config.
// Live: the limiter's state carries over a change of limits; turning it off
// and on again reseeds it from measured q at rest (do that standing).
extern std::atomic<float> g_limit_vmax;
extern std::atomic<float> g_limit_amax;
extern std::atomic<float> g_limit_jmax;
// -- stand clock option (core 0 -> core 1) ---------------------------------
// Written by the CLI (`standclock`), read by ctrl every tick: what the gait
// clock does at a plain stand for a policy trained with it running
// (obs::StandClock -- kRun as trained, kFreeze, kCoast to g_stand_phase).
// Boot state kRun: not persistent, off until hardware-tested. A policy
// trained with kClockStandFreeze holds the clock whatever this says.
extern std::atomic<uint8_t> g_stand_clock;     // an obs::StandClock
extern std::atomic<float> g_stand_phase;       // rad, the kCoast target
// Bench diagnostic (2026-09-03): freeze parts of the policy OBSERVATION at
// their nominal stand values while the loop runs, to find which sensor
// closes the oscillation loop. Bits: 1 = up-vector -> (0,0,1), 2 = gyro -> 0,
// 4 = dq -> 0. The beacon/tilt guard keep the REAL values. CLI `obsfreeze`.
constexpr uint32_t kObsFreezeUp = 1, kObsFreezeGyro = 2, kObsFreezeDq = 4;
extern std::atomic<uint32_t> g_obs_freeze;
// Bench diagnostic: multiply the gyro obs by this (1 = as measured).
extern std::atomic<float> g_obs_gyro_gain;

// -- command mailbox (core 0 -> core 1) ------------------------------------
// A length-1 queue written with xQueueOverwrite: latest command wins and stale
// commands can never pile up behind a late tick.
struct CommandMsg {
    linkproto::Command cmd;
    float rx_ms = 0.0f;  // when the frame arrived, on ctrl's clock
};
extern QueueHandle_t g_cmd_mailbox;

// -- telemetry snapshot (core 1 -> core 0) ---------------------------------
// Single writer (ctrl), single reader (housekeeping). Read may tear across
// fields; every consumer is a human-facing 10 Hz report, so that is fine and
// cheaper than a queue.
struct TelemetrySnapshot {
    std::atomic<uint32_t> seq_echo{0};
    std::atomic<uint8_t> state{0};
    std::atomic<uint16_t> vbat_mv{0};
    // The torso up vector. up_z alone is the tilt MAGNITUDE -- how far from
    // upright, never which way -- so all three go out when a commander asks
    // for attitude (linkproto::kFlagAtt). ctrl_task has had the full vector
    // in imu::Sample::up every tick since the beginning and was throwing two
    // thirds of it away here.
    std::atomic<float> up_x{0.0f};
    std::atomic<float> up_y{0.0f};
    std::atomic<float> up_z{0.0f};
    std::atomic<float> vx_est{0.0f};
    std::atomic<float> wz_est{0.0f};
    std::atomic<uint32_t> servo_err{0};      // bit b = bus joint b
    std::atomic<uint8_t> loop_late_pct{0};
    std::atomic<uint32_t> ticks{0};
    std::atomic<uint32_t> overruns{0};
    std::atomic<uint32_t> worst_tick_us{0};

    // Per-phase tick cost, last completed tick (us). firmware-design section 4
    // budgeted the whole tick at ~8-10 ms; the first hardware run measured 32
    // ms with every tick late and no servo faults, which none of the budget
    // lines explains. These say where it actually goes instead of guessing.
    std::atomic<uint32_t> us_read{0};    // sync-read the fitted servos
    std::atomic<uint32_t> us_imu{0};     // IMU sample (stub today)
    std::atomic<uint32_t> us_obs{0};     // obs assembly + history
    std::atomic<uint32_t> us_net{0};     // policy forward
    std::atomic<uint32_t> us_write{0};   // sync-write targets
    std::atomic<uint32_t> us_other{0};   // tick total minus the above
};
extern TelemetrySnapshot g_telemetry;

// -- observation dump (core 1 -> core 0) -----------------------------------
// The same single-writer split as TelemetrySnapshot, but the payload is too
// big to tear harmlessly -- a diagnostic that mixes tick t's q with tick
// t+1's frame would invent the very sign/frame error it is there to find. So
// it is double-buffered with a sequence counter instead (obs_dump.h): ctrl
// writes the slot the reader is not in, housekeeping copies and re-checks the
// counter. No lock in the tick, no allocation, and a copy the writer overran
// is DROPPED rather than reported.
//
// ctrl writes the buffer and only reads the mode; housekeeping writes the
// mode (`obsdump on|off|once`) and only reads the buffer.
extern ObsDump g_obs_dump;

// -- measured joint pose (core 1 -> core 0), for the mirror-mode beacon -----
// ctrl publishes g_q every armed tick, right after the bus read; wifi_link
// copies it into the kTlmLenExt beacon -- but ONLY for a commander whose
// frames carry kFlagPose, and only while the publish count is still moving
// (joint_pose.h). Same double-buffer-plus-counter shape as ObsDump, same
// reason: ten loose atomics would tear across ticks.
extern JointPose g_joint_pose;
// The wire frame carries every BUS joint, in bus order (obs/bus_map.h),
// whatever the policy drives. Changing the bus changes protocol.py first.
static_assert(linkproto::kNumJoints ==
                  static_cast<size_t>(obs::kNumBusJoints),
              "linkproto::kNumJoints must match the bus joint set");
static_assert(obs::kNumBusJoints <= 32,
              "servo_err is a u32: one bit per bus joint");

// The bus object itself: constructed once in app_main, used by ctrl during a
// run and by the CLI while benched. See g_mode_request for the handover rule.
extern scsbus::Bus* g_bus;

// Live servo calibration, owned by the control task and restored from NVS at
// boot. `ctrl` only ever READS it; the CLI is the sole writer, and every
// mutating `cal` subcommand requires bench mode -- in that state ctrl has
// already handed back the bus and returns before touching g_cal, so there is
// no cross-core race and no mutex in the control path.
obs::Calibration& calibration();

// True when boot found a valid blob in NVS. Shown by `cal` so nobody mistakes
// freshly-defaulted values for a real calibration, and gate-kept by cmdMode:
// no calibration, no run.
//
// Atomic since 2026-08-30, when the WiFi beacon became a second reader on
// another task (the kDiagCalOk bit). Written only by the housekeeping task --
// the `cal` subcommands -- after app_main sets it before any task starts.
extern std::atomic<bool> g_cal_from_nvs;

// The pack under-voltage guard, owned and written by the control task. The
// CLI's `batt` reads it (a torn read is a human-facing report, same rule as
// TelemetrySnapshot) and `batt reset` WRITES it -- which is why that one is
// bench-only, exactly like the mutating `cal` subcommands: in bench mode ctrl
// returns before touching the guard, so there is no cross-core race.
battguard::Guard& battGuard();
// The guard is fed in BOTH modes since issue #109 (benched, on the INA219
// alone), so the CLI no longer writes it: `batt reset` bumps this and ctrl
// resets the guard on its next tick, benched only. One writer each side.
extern std::atomic<uint32_t> g_batt_reset_req;

// -- the pack voltage from the board's INA219 (housekeeping -> ctrl, beacon) --
// main/pack_sense.cpp reads the chip on the I2C bus at 10 Hz from the
// housekeeping task (never on core 1) and stores the reading, then bumps the
// count. g_pack_mv is 0 when there is no fresh reading (no chip, a NAK, stale
// for 1 s). ctrl judges freshness by the count (ctrl_task.cpp packMvForGuard),
// so a stalled housekeeping cannot hand the guard an old value as a new one.
extern std::atomic<uint16_t> g_pack_mv;
extern std::atomic<uint32_t> g_pack_reads;
// `batt pack on|off` (CLI writes, ctrl reads every tick): whether the guard
// takes the INA219 at all. On at boot; off is the escape hatch should the
// chip misread on a robot (RAM only, back on at the next boot).
extern std::atomic<bool> g_pack_guard_on;
// ctrl writes every tick: the guard took the INA219's reading (the beacon's
// kPwrGuardPack).
extern std::atomic<bool> g_pack_guarding;

// The fitted bus joints, from the live calibration: their bus indices and
// servo IDs in bus order. Returns the count. Housekeeping and ctrl both call
// it, each at a point where the calibration cannot change underneath (the
// CLI writes it only while benched; ctrl reads it at the arm handover).
int fittedBusJoints(const obs::Calibration& cal, int* bus_out,
                    uint8_t* id_out);

// The on-board IMU, for the bring-up CLI. Null when the part did not answer
// at boot and the loop is running on the stub -- callers must check, because
// "no IMU" is a normal bench state, not an error.
//
// Same ownership rule as the servo bus: `imu` subcommands that WRITE (bias
// calibration, mount) are bench-only, because in bench mode ctrl is not
// reading the sensor and there is no cross-core race. Reads are reports and
// follow the TelemetrySnapshot rule -- a torn value is a human's problem, not
// the control loop's.
imu::Qmi8658Imu* onboardImu();
// The board's I2C bus object, whether or not the IMU answered at boot: the
// INA219 (main/pack_sense.cpp) and the bench's extra devices hang off it, under
// the same lock as the IMU sampler. Its bus may still be down (busInit failed):
// addDevice() then returns null and the caller degrades.
imu::Qmi8658Imu& boardI2c();

// True when boot found a valid IMU calibration in NVS. False means the gyro
// bias is zero and the mount is identity, which on this robot is wrong on
// both counts -- `imu` says so loudly rather than letting it pass.
extern bool g_imu_cal_from_nvs;

}  // namespace robot
