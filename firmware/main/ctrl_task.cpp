// The 50 Hz control loop (firmware-design section 1), pinned to core 1.
//
// Nothing here allocates, blocks on core 0, or takes a lock. The task blocks
// on a direct-to-task notification from a hardware esp_timer, so the wake
// jitter is microseconds rather than scheduler ticks.
#include "ctrl_task.h"

#include <math.h>
#include <string.h>

#include "balance/roll_pi.h"
#include "balance/stance_trim.h"
#include "battguard/guard.h"
#include "battguard/pack.h"
#include "esp_attr.h"
#include "esp_task_wdt.h"
#include "esp_timer.h"
#include "fallguard/fallguard.h"
#include "flailguard/flailguard.h"
#include "flailguard/heading_hold.h"
#include "flight_rec.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "gaitplay/track.h"
#include "getup/deployed.h"
#include "imu_sampler.h"
#include "leg_odom.h"
#include "linkproto/watchdog.h"
#include "cmdslew/envelope_rates.h"
#include "mech_envelope.h"
#include "obs/actuation.h"
#include "obs/assembler.h"
#include "policy/mlp.h"
#include "power_rail.h"
#include "shared.h"
#include "walkref/deployed.h"

namespace robot {
namespace {

constexpr int kTickUs = 20000;                 // 20 ms == obs::kControlDt
constexpr uint32_t kOverrunUs = 2 * kTickUs;   // trips torque release

// Statically allocated task (firmware-design section 4: no dynamic task
// creation after init).
constexpr int kStackWords = 6144;
StackType_t g_stack[kStackWords];
StaticTask_t g_tcb;
TaskHandle_t g_task = nullptr;
esp_timer_handle_t g_tick_timer = nullptr;

// Loop-owned state. Single writer, never shared.
imu::Imu* g_imu = nullptr;
linkproto::Watchdog g_dog;
// The operator command's slew (cmdslew.h, #266): ahead of the observation, on (vx, vy, wz). Rates
// come from the deployed run's generated envelope; none there = off = the command as it arrives.
cmdslew::CommandSlew g_cmd_slew;
// Outlives g_dog across bench/run handovers -- it has to see the ARM edge
// that ENDS a run (linkproto/watchdog.h).
linkproto::ArmLatch g_arm;
// The "reset the servos" request. Fed in both modes, exactly like g_arm --
// its whole point is to work while benched, fallen or E-stopped.
linkproto::HomeLatch g_home;
battguard::Guard g_batt;
obs::Calibration g_cal;
obs::History g_hist;
obs::GaitClock g_clock(obs::kGaitFreqHz);
obs::VelocityEstimator g_vel;

float g_prev_action[obs::kActDim];
float g_frame[obs::kFrameDim];
float g_obs[obs::kObsDim];
float g_action[obs::kActDim];
float g_raw_angle[obs::kNumJoints];     // this tick's targets before the shaper and the ramp
float g_q[obs::kNumJoints];
float g_dq[obs::kNumJoints];
int32_t g_target_steps[obs::kNumJoints];
uint16_t g_target_speed[obs::kNumJoints];

// C2 command shaping (obs/actuation.h): the policy's raw 50 Hz targets go
// through three cascaded lags so the trajectory the servos chase has
// continuous velocity and acceleration, and each SYNC WRITE carries the speed
// that reaches the shaped target by the next tick -- instead of the max-speed
// slam-and-wait that put a 50 Hz velocity square wave on every joint.
// prev_action stays the RAW policy output: that is what the policy saw in
// training; the shaper is downstream of the policy's world.
obs::CommandShaper g_shaper;
// Motion limiter (obs/actuation.h): per-joint vmax / amax with braking
// look-ahead (+ optional jerk boxcar) on what is about to be WRITTEN -- after
// the shaper and the takeover ramp, before the goal ticks -- so no joint is
// ever asked to start or stop harder than amax. Its velocity is the goal
// speed of every policy joint while it is on. Seeded and invalidated exactly
// where the shaper is; off at boot (shared.h g_limit_*), `limit` turns it on.
obs::MotionLimiter g_limiter;
float g_limit_cfg[3] = {0.0f, 0.0f, 0.0f};    // deg units g_limiter was last configured with
float g_limit_vel[obs::kNumJoints];           // rad/s, this tick's limited velocity
static_assert(obs::kGoalSpeedMax == scsbus::kMaxGoalSpeed,
              "obs's speed ceiling must match the servo's");
// Every fitted servo goes out in one SYNC WRITE and comes back in one SYNC READ call.
static_assert(scsbus::kMaxServos >= static_cast<size_t>(obs::kNumBusJoints),
              "the whole bus must fit one sync read and one sync write");
// The BUS side (obs/bus_map.h). The loop reads and writes every FITTED bus
// joint (Calibration::fitted), not just the policy's: the policy's joints
// get the policy's targets, and every other fitted servo -- the neck and arms
// under a legs-only policy that does not hold them -- is HELD where it was
// measured at takeover. Unfitted servos (IDs 13-17 on the legs-only robot) are not
// on the wire at all: a SYNC READ that waits on an absent servo costs its
// whole timeout every tick. The fitted list is taken from the calibration
// at the arm handover, when the CLI cannot be changing it.
scsbus::Feedback g_fb[obs::kNumBusJoints];   // bus-indexed, last reply kept
bool g_fb_ok[obs::kNumBusJoints];            // answered THIS tick
float g_qbus[obs::kNumBusJoints];            // measured, rad; 0 if never read
int g_nfit = 0;
int g_fit_bus[obs::kNumBusJoints];           // fitted slot -> bus index
int g_fit_pol[obs::kNumBusJoints];           // fitted slot -> policy index, -1
uint8_t g_fit_id[obs::kNumBusJoints];        // fitted slot -> servo ID
scsbus::Feedback g_fit_fb[obs::kNumBusJoints];
bool g_fit_ok[obs::kNumBusJoints];
// The hold of a fitted servo the policy does not drive: its measured ticks at
// the first acting tick after an arm (or the first tick it answers). A servo
// the deployed run holds at a trained target (obs_spec.h kHeld*) ramps from
// there to that target; any other stays where it was measured.
int32_t g_hold_steps[obs::kNumBusJoints];
bool g_hold_valid[obs::kNumBusJoints];
// One SYNC WRITE's worth, in fitted-slot order.
uint8_t g_wr_id[obs::kNumBusJoints];
int32_t g_wr_steps[obs::kNumBusJoints];
uint16_t g_wr_speed[obs::kNumBusJoints];
bool g_torque_on = false;
bool g_primed = false;

// Takeover ramp (issue #29, loop-owned). The tick the policy takes the bus
// after a bench->run handover it used to SNAP the joints from the bench's
// rigid zero hold straight to its own targets -- an actuation step training
// never produced, into a policy whose history ring holds nothing but its
// first frame. Two armed ground sessions fell within seconds of exactly that
// handover on 2026-08-31. So for the first kArmRampMs of ACTING ticks the
// written targets blend from the pose MEASURED at takeover toward the
// policy's shaped targets: target = mix(q_hold, shaped, r), r 0->1. The
// blend sits after the shaper and before angleToSteps, so the goal-speed
// streaming chases the blended trajectory; prev_action stays the RAW policy
// output, same rule as the shaper -- the ramp is downstream of the policy's
// world. Deliberately NOT mirrored in sil_lib.cpp: the SIL harness has no
// bench/run handover (sil_reset IS its episode start) and its column
// comparability must not move.
constexpr int kArmRampMs = 1000;
constexpr int kArmRampTicks =
    static_cast<int>(kArmRampMs / (obs::kControlDt * 1000.0f) + 0.5f);
float g_ramp_hold[obs::kNumJoints];   // measured pose at the takeover tick
int g_ramp_ticks = kArmRampTicks;     // >= kArmRampTicks == ramp done
bool g_ramp_held = false;             // g_ramp_hold captured yet?

// Fall latch (loop-owned): the shared fallguard::Detector with the POLICY
// limits (fallguard.h: tilt past 45 deg for 200 ms). The bench path runs the
// same module (cli.cpp fallTick) and takes this latch over after the disarm.
fallguard::Detector g_fall;

// A get-up policy trained around a recorded reference (components/getup; getup::kFitted, only such a
// build): the reference, the phase, the start's heading, and the guard that stands in for the fall
// guard until the robot is up. Starts at every torque engage, stops on every limp tick.
getup::Player g_getup;
void getupNote(uint8_t what) {
    g_getup_note.store(what);
    g_getup_off_deg.store(g_getup.offDeg());
    g_getup_joints_off.store(g_getup.jointsOff());
    g_getup_notes.fetch_add(1);      // housekeeping says it
}
// This tick's get-up guard: the attitude, then the joints just read against the goals written on the
// last tick (g_target_steps, what went on the bus). All of it is in RAM already.
getup::Event getupGuard(const imu::Sample& s, uint32_t dt_ms) {
    getup::Event e = g_getup.sense(s.valid, s.quat, dt_ms);
    if (e != getup::Event::kNone) return e;
    float goal[obs::kNumJoints];
    bool fresh[obs::kNumJoints];
    for (int i = 0; i < obs::kNumJoints; ++i) {
        goal[i] = obs::stepsToAngle(i, g_target_steps[i], g_cal);
        fresh[i] = g_fb_ok[obs::policyToBus(i)];
    }
    return g_getup.track(goal, g_q, fresh, dt_ms);
}

// A walk policy trained around the walking reference (components/walkref; walkref::kFitted, only such a
// build): the reference on the observed command, phase and IMU, and the rules around it (player.h). Back
// to its start at every arm and on every limp tick.
walkref::Player g_walk;
float g_walk_stand[obs::kNumJoints];     // the pose it stands in: the flail guard's stand

// This tick's reference, from what the policy observes. phase: the clock's before this tick's advance.
void walkTick(const obs::Inputs& in, const imu::Sample& s) {
    walkref::Sensed w;
    // The real IMU, not the obsfreeze'd copy: this is balance feedback, and a frozen one is a fault.
    memcpy(w.up, s.up, sizeof w.up);
    memcpy(w.gyro, s.gyro, sizeof w.gyro);
    w.legs_ok = true;
    for (int i = 0; i < obs::kNumJoints; ++i) {
        w.leg_pos[i] = g_q[i];
        w.legs_ok = w.legs_ok && g_fb_ok[obs::policyToBus(i)];
    }
    for (int i = 0; i < 2; ++i) {
        w.shoulder[i] = g_qbus[walkref::kShoulderBus[i]];
        w.shoulder_ok[i] = g_fb_ok[walkref::kShoulderBus[i]];
    }
    const int64_t t0 = esp_timer_get_time();
    g_walk.tick(in.cmd, in.phase, obs::kGaitFreqHz, w);
    const walkref::Output& o = g_walk.output();
    g_walkref.us.store(static_cast<uint32_t>(esp_timer_get_time() - t0));
    g_walkref.flags.store(o.flags);
    g_walkref.h.store(o.h);
    g_walkref.rock_hat.store(o.rock_hat);
    g_walkref.rock.store(walkref::measuredRock(g_walk.input().leg_pos, g_walk.input().leg_goal));
    for (int i = 0; i < 2; ++i) {
        g_walkref.shoulder[i].store(g_walk.input().shoulder[i] - g_walk.state().sh_base[i]);
    }
    g_walkref.inputs.store(static_cast<uint8_t>((g_walk.shouldersUsed() ? kWalkRefShoulders : 0) |
                                                (g_walk.legsUsed() ? kWalkRefLegs : 0) |
                                                (g_walk.holding() ? kWalkRefHolding : 0)));
}

// Flail guard (loop-owned; components/flailguard has the criteria, the
// limits and the recording they were tuned on). It judges the POLICY every
// acting tick; on a trip -- or a soft operator stop -- the loop holds
// instead of going limp: holdAndDisarm() below.
flailguard::Detector g_flail;
// ... and what a trip during a walk does instead of holding (flailguard.h
// WalkRecovery, Tom 2026-11-05): the policy keeps balancing, its command is
// taken to the stand, the guard pauses, then judges the stand afresh.
flailguard::WalkRecovery g_walkrec;
// ... whose grace window still judges tilt (flailguard.h kGraceLimits).
flailguard::Detector g_flail_grace(flailguard::kGraceLimits);
// The IMU heading loop around the walking policy (heading_hold.h): on by default (Tom
// 2026-11-06: "heading hold seems like something we'd always want"), `heading off` on the tether.
flailguard::HeadingHold g_heading;

// The stance trim on the gait clock (`trim policy on`, shared.h g_ptrim_on): the firmware's own
// balance::StanceTrim driven by TrimDriver from gaitplay::supportFromPhase(phase, walking) -- the same
// mechanism the bench track uses, and what sim/trim_kernel.py adds in training. Loop-owned.
balance::StanceTrim g_ptrim;
balance::TrimDriver g_ptrim_drv{g_ptrim};
int g_ptrim_il = -1, g_ptrim_ir = -1;  // policy index of the L / R hip roll (-1: not a policy joint)
bool g_ptrim_run = false;              // g_ptrim_on as taken at this run's arm (no mid-run switch)

// The link's command asks for locomotion or a step: any of vx, vy, wz past the
// run's stand band (obs::kStandBand), lift or the foot offsets off the plain
// stand (the same thresholds as the flail guard's stand gate below). Crouch
// alone is not a walk.
bool walkCmd(const float* cmd) {
    const auto at = [cmd](int i, float dflt) { return i < obs::kNumCmd ? cmd[i] : dflt; };
    return fabsf(at(0, 0.0f)) > obs::kStandBand || fabsf(at(1, 0.0f)) > obs::kStandBand ||
           fabsf(at(2, 0.0f)) > obs::kStandBand || fabsf(at(4, 0.0f)) >= 0.5f ||
           fabsf(at(5, 0.0f)) > 0.005f || fabsf(at(6, 0.0f)) > 0.005f;
}
float g_flail_limit[obs::kNumJoints];      // rad, per policy joint (poseLimitDeg)
// Set on a hold: the bench handover that follows keeps torque ON (the servos
// keep the hold goals) instead of releasing it, and housekeeping takes the
// hold over (shared.h g_armed_holds). Every other way to bench still releases.
bool g_hold_on_bench = false;
// Operator stops this loop has seen (shared.h g_op_stops): synced every
// benched tick, so only a stop that arrives while armed -- or in the very
// tick of the handover -- acts.
uint32_t g_stops_seen = 0, g_estops_seen = 0;

// Rolling late-tick statistics for telemetry.
uint32_t g_ticks = 0, g_late = 0;

void IRAM_ATTR onTick(void*) {
    BaseType_t woke = pdFALSE;
    vTaskNotifyGiveFromISR(g_task, &woke);
    if (woke) portYIELD_FROM_ISR();
}

// Release every servo in one broadcast frame. This is the failsafe path, so it
// must be the cheapest thing in the file.
void releaseAll() {
    if (g_bus) g_bus->torqueEnable(scsbus::kBroadcastId, false);
    g_torque_on = false;
}

void engageAll() {
    if (g_bus) g_bus->torqueEnable(scsbus::kBroadcastId, true);
    g_torque_on = true;
}

// The hold (flail guard / soft operator stop): every fitted servo's goal to
// the position it reported THIS tick, written with torque as it is -- one
// SYNC WRITE, speed field 0 (the servo's own maximum: stop where you are,
// stiffly). A servo that did not answer this tick keeps its last goal.
// Returns the frame size, for the flight record.
//
// Why freeze rather than ramp to home: it stops putting energy in on this very
// tick; the trip comes early (the guard is tuned to fire within ~0.3 s of the
// first sign), so the frozen pose is still near the stand; and a new
// trajectory from inside the loop into a robot mid-disturbance is exactly the
// kind of motion nobody has validated. The way back to home is the bench's
// own, verified `home` (2.5 s minimum-jerk, play take-up, readback), which
// housekeeping runs once the robot is upright and still (cli.cpp flailTick).
int writeHoldHere() {
    int nwr = 0;
    for (int k = 0; k < g_nfit; ++k) {
        const int b = g_fit_bus[k];
        if (!g_fb_ok[b]) continue;
        g_wr_id[nwr] = g_fit_id[k];
        g_wr_steps[nwr] = g_fb[b].position;
        g_wr_speed[nwr] = 0;
        ++nwr;
    }
    if (g_bus && g_torque_on && nwr > 0) {
        g_bus->syncWritePositions(g_wr_id, g_wr_steps, static_cast<size_t>(nwr));
    }
    return nwr;
}

// End the run HOLDING: the policy has stopped (the caller writes nothing of
// it this tick), the servos keep the hold goals, the bench handover on the
// next tick skips its torque release, and housekeeping is told why.
void holdAndDisarm(linkproto::ArmResult why, uint8_t trip, float value, int joint) {
    g_hold_on_bench = g_torque_on;
    g_armed_hold_trip.store(trip);
    g_armed_hold_value.store(value);
    g_armed_hold_joint.store(joint);
    g_armed_hold_torque.store(g_torque_on);
    g_arm_result.store(static_cast<uint8_t>(why));
    g_armed_holds.fetch_add(1);
    g_mode_request.store(Mode::kBench);     // toward bench only: shared.h
}

uint32_t fittedMask() {
    uint32_t m = 0;
    for (int k = 0; k < g_nfit; ++k) m |= 1u << g_fit_bus[k];
    return m;
}

// Read every fitted servo in one SYNC READ, fill g_qbus and the policy's
// g_q / g_dq, and return the fault bitmask (bit b = bus joint b).
uint32_t readJoints(float dt) {
    uint32_t faults = 0;
    for (int b = 0; b < obs::kNumBusJoints; ++b) g_fb_ok[b] = false;
    if (!g_bus || g_nfit == 0) return fittedMask();
    g_bus->syncReadFeedback(g_fit_id, static_cast<size_t>(g_nfit), g_fit_fb,
                            g_fit_ok);
    for (int k = 0; k < g_nfit; ++k) {
        const int b = g_fit_bus[k];
        if (!g_fit_ok[k]) {
            faults |= 1u << b;
            continue;                       // hold the last angle for this one
        }
        g_fb[b] = g_fit_fb[k];
        g_fb_ok[b] = true;
        g_qbus[b] = obs::busStepsToAngle(b, g_fb[b].position, g_cal);
        if (g_fb[b].status) faults |= 1u << b;
    }
    // The policy's view: its joints are fitted (cmdMode refuses to arm
    // otherwise), so each one's angle is its bus joint's.
    for (int i = 0; i < obs::kNumJoints; ++i) {
        const int b = obs::policyToBus(i);
        if (g_fb_ok[b]) g_q[i] = obs::stepsToAngle(i, g_fb[b].position, g_cal);
    }
    // Velocity source: the servo's own register 58. The finite-difference
    // alternative is kept alive (and fed) so the sys-ID open question in
    // firmware-design section 8 can be settled by flipping one branch.
    for (int i = 0; i < obs::kNumJoints; ++i) {
        const int b = obs::policyToBus(i);
        g_dq[i] = g_fb_ok[b]
                      ? obs::stepsPerSecToRadPerSec(i, g_fb[b].speed, g_cal)
                      : 0.0f;
    }
    float fd[obs::kNumJoints];
    g_vel.update(g_q, dt, fd);
    (void)fd;
    return faults;
}

void publish(linkproto::LinkState st, uint32_t faults, const float up[3],
             uint8_t vbat_dv, uint32_t tick_us) {
    g_telemetry.state.store(static_cast<uint8_t>(st));
    g_telemetry.seq_echo.store(g_dog.lastSeq());
    g_telemetry.servo_err.store(faults);
    // All three, not just z: z alone is how FAR from upright, never which
    // way. A commander that asks with kFlagAtt gets the vector.
    g_telemetry.up_x.store(up[0]);
    g_telemetry.up_y.store(up[1]);
    g_telemetry.up_z.store(up[2]);
    g_telemetry.vbat_mv.store(static_cast<uint16_t>(vbat_dv) * 100u);
    g_telemetry.ticks.store(g_ticks);
    g_telemetry.overruns.store(g_late);
    if (tick_us > g_telemetry.worst_tick_us.load()) {
        g_telemetry.worst_tick_us.store(tick_us);
    }
    g_telemetry.loop_late_pct.store(static_cast<uint8_t>(
        g_ticks ? (100u * g_late) / g_ticks : 0u));
}

// Flight recorder hook (flight_rec.h): one record per armed tick, built from
// what this tick already holds -- the SYNC READ above is the feedback, so the
// recorder adds no bus traffic. Off, it is one relaxed load; on, an encode
// into a lock-free ring (max cost: `rec` status, max push ctrl).
//
// Every armed tick passes here exactly once, limp ones included, with its goals
// already on the wire: so the leg odometry (leg_odom.h, a build option) ticks
// here too, on the same reading and whether or not the recorder is on.
void recordFlight(int64_t t0, int64_t t_read0, int64_t t_read1,
                  linkproto::LinkState st, const imu::Sample& s, int nwr,
                  const obs::Inputs* in, uint8_t vbat_dv) {
    if constexpr (odom::kFitted) {
        odom::Reading r;
        r.nfit = g_nfit;
        r.fit_bus = g_fit_bus;
        r.fb = g_fit_fb;
        r.ok = g_fit_ok;
        r.cal = &g_cal;
        r.quat = s.quat;
        r.imu_valid = s.valid;
        r.imu_age_us = t0 - static_cast<int64_t>(s.t_us);
        odom::tick(odom::Loop::kCtrl, t0, r);
    }
    if (!flight::enabled()) return;
    flight::CtrlView v;
    v.t0_us = t0;
    v.tick = g_ticks;
    v.read0_us = t_read0;
    v.read1_us = t_read1;
    v.link_state = static_cast<uint8_t>(st);
    v.torque_on = g_torque_on;
    v.fallen = g_fall.fallen();
    v.imu = &s;
    v.nfit = g_nfit;
    v.fit_bus = g_fit_bus;
    v.fit_pol = g_fit_pol;
    v.fb = g_fb;
    v.fb_ok = g_fb_ok;
    v.nwr = nwr;
    v.wr_id = g_wr_id;
    v.wr_steps = g_wr_steps;
    // the speeds went on the wire iff shaping or limiting (the act path's rule)
    v.wr_speed = (g_shape_hz.load() > 0.0f ||
                  (g_limit_vmax.load() > 0.0f && g_limit_amax.load() > 0.0f))
                     ? g_wr_speed : nullptr;
    if (in) {
        v.target = g_raw_angle;
        v.cmd = in->cmd;
        v.ncmd = obs::kNumCmd;
        v.phase = in->phase;
    }
    v.vbat_mv = static_cast<uint16_t>(vbat_dv * 100u);
    v.batt = g_batt.torqueMustRelease() ? 2 : (g_batt.latched() ? 1 : 0);
    v.cal = &g_cal;
    flight::recordCtrl(v);
}

// The INA219's pack voltage for the guard this tick (shared.h g_pack_mv), or 0.
// Housekeeping reads the chip at 10 Hz and bumps g_pack_reads on every good
// read; a count that has not moved for kPackStaleTicks is a stalled or missing
// sense, and the guard must hear "no data" rather than the last value forever.
// Two loads, no I2C: the read itself never runs on this core.
constexpr int kPackStaleTicks = 50;   // 1 s at 50 Hz: ten missed 10 Hz reads
uint32_t g_pack_reads_seen = 0;
int g_pack_idle_ticks = kPackStaleTicks;
uint16_t packMvForGuard() {
    const uint32_t reads = g_pack_reads.load();
    if (reads != g_pack_reads_seen) {
        g_pack_reads_seen = reads;
        g_pack_idle_ticks = 0;
    } else if (g_pack_idle_ticks < kPackStaleTicks) {
        ++g_pack_idle_ticks;
    }
    if (g_pack_idle_ticks >= kPackStaleTicks || !g_pack_guard_on.load()) return 0;
    return g_pack_mv.load();
}
uint32_t g_batt_resets_seen = 0;

void ctrlTask(void*) {
    esp_task_wdt_add(nullptr);
    uint8_t vbat_dv = 0;

    for (;;) {
        ulTaskNotifyTake(pdTRUE, portMAX_DELAY);
        const int64_t t0 = esp_timer_get_time();
        esp_task_wdt_reset();
        ++g_ticks;

        const float now_ms = static_cast<float>(t0) / 1000.0f;
        // Power lite: the rail, in both modes, before the mode is read: a rail that
        // went down benches the loop on this very tick (main/power_rail.h).
        if constexpr (rail::kFitted) rail::ctrlTick(static_cast<uint32_t>(t0 / 1000));
        const bool benched = g_mode_request.load() == Mode::kBench;
        // The pack guard's input from the INA219, in both modes (battguard/pack.h).
        const uint16_t pack_mv = packMvForGuard();
        g_pack_guarding.store(pack_mv >= battguard::kPackFloorMv);
        // `batt reset` (cli.cpp cmdBatt), applied here: this task is the guard's one
        // writer. Benched only; a request that finds the loop armed is dropped.
        {
            const uint32_t resets = g_batt_reset_req.load();
            if (resets != g_batt_resets_seen) {
                g_batt_resets_seen = resets;
                if (benched) g_batt.reset();
            }
        }

        // -- bench handover ------------------------------------------------
        if (benched) {
            // Operator stops arriving while benched are housekeeping's
            // (shared.h g_op_stops); this loop forgets them, so none is
            // stored up for the next arm. Read order: stops, then estops.
            g_stops_seen = g_op_stops.load();
            g_estops_seen = g_op_estops.load();
            if (g_ctrl_owns_bus.load()) {
                // Never hand the CLI a live robot -- except a HOLD (flail
                // guard / soft stop), which housekeeping takes over by name
                // (cli.cpp flailTick) and which must not sag on the way.
                if (!g_hold_on_bench) {
                    releaseAll();
                    // Every disarm ends here. A hold keeps the rail with its torque.
                    if constexpr (rail::kFitted) rail::dropFromCtrl(railguard::DropWhy::kDisarm);
                }
                g_hold_on_bench = false;
                g_torque_on = false;        // ctrl's view ends here; a re-arm engages
                g_ctrl_owns_bus.store(false);
                g_primed = false;
                g_shaper.invalidate();
                g_limiter.invalidate();
            }
        } else if (!g_ctrl_owns_bus.load()) {
            // The fitted bus set for this run, from the calibration as it
            // stands at the handover (the CLI writes it only while benched).
            g_nfit = fittedBusJoints(g_cal, g_fit_bus, g_fit_id);
            for (int k = 0; k < g_nfit; ++k) {
                g_fit_pol[k] = obs::busToPolicy(g_fit_bus[k]);
            }
            for (int b = 0; b < obs::kNumBusJoints; ++b) {
                g_hold_valid[b] = false;
            }
            g_ctrl_owns_bus.store(true);
            g_dog = linkproto::Watchdog();
            g_cmd_slew.configure(cmdslew::kDeployedRates, obs::kControlDt);
            g_cmd_slew.reset();     // a (re)arm starts at the stand
            g_hist = obs::History();
            memset(g_prev_action, 0, sizeof g_prev_action);
            g_primed = false;
            g_shaper.invalidate();
            g_limiter.invalidate();
            // Fresh run, fresh fall latch: `bench` + `run` is the tethered
            // clear (and a disarm + arm the wireless one), and the operator
            // doing it is looking at the robot.
            g_fall.clear();
            g_getup.stop();
            // ... and a fresh flail guard: every filter, run and the latch.
            g_flail.reset();
            g_walkrec.reset();
            g_flail_grace.reset();
            g_heading.reset();
            if constexpr (walkref::kFitted) g_walk.stop();
            g_hold_on_bench = false;
            // Fresh takeover ramp: re-arm it for this run's first acting
            // ticks. The hold pose is captured lazily at the first tick
            // that actually writes targets (the link may sit RELAX for a
            // while after `run`), from that tick's measured g_q.
            g_ramp_ticks = 0;
            g_ramp_held = false;
            // a fresh stance trim with the CLI's gains and learned trims (`trim policy on`)
            {
                balance::TrimConfig tc;
                tc.kp = g_ptrim_kp.load();
                tc.ki = g_ptrim_ki.load();
                if (balance::validateTrim(tc) != nullptr) tc = balance::TrimConfig();
                g_ptrim.configure(tc);
                g_ptrim.stop();
                g_ptrim.setLearned('L', g_ptrim_tl.load());
                g_ptrim.setLearned('R', g_ptrim_tr.load());
                g_ptrim_drv.reset();
                g_ptrim_run = g_ptrim_on.load();
                for (int i = 0; i < obs::kNumJoints; ++i) {
                    if (!strcmp(obs::kJointNames[i], "L_hip_roll")) g_ptrim_il = i;
                    if (!strcmp(obs::kJointNames[i], "R_hip_roll")) g_ptrim_ir = i;
                }
            }
        }

        // -- drain the command mailbox (latest wins) -----------------------
        // In BOTH modes: while benched the watchdog is idle and the link
        // commands nothing, but the ArmLatch must still see every frame --
        // an ARM edge is how the wireless client arms the loop. The edge is
        // published, not acted on here; shared.h says why.
        CommandMsg msg;
        while (xQueueReceive(g_cmd_mailbox, &msg, 0) == pdTRUE) {
            bool want_armed = false;
            if constexpr (rail::kFitted) {
                // The E-stop latch's way out, as Watchdog::accept's is.
                if (!msg.cmd.enabled() && !msg.cmd.arm() && !msg.cmd.estop()) rail::disabledFromCtrl();
                // Benched, the watchdog below never sees this frame. A rail powered for
                // `rail on` or a home still has to go on the console's E-stop press.
                rail::commanderFrame(msg.cmd.estop());
            }
            bool arm_edge = g_arm.update(msg.cmd.flags, want_armed);
            if constexpr (rail::kFitted) {
                if (arm_edge && railguard::armEdgeRefused(want_armed, msg.cmd.estop())) {
                    g_arm_result.store(static_cast<uint8_t>(linkproto::ArmResult::kRailDown));
                    arm_edge = false;
                }
            }
            if (arm_edge) {
                g_link_arm_level.store(want_armed);
                g_link_arm_edges.fetch_add(1);
            }
            // A home edge is published, never acted on here: the move is a
            // bench-mode CLI bus transaction and this task must not block on
            // one. Housekeeping benches the loop and then runs it -- which
            // is also why this needs no special case for the fall latch or
            // the E-stop. Both leave the frames flowing to exactly here.
            if (g_home.update(msg.cmd.flags)) {
                g_link_home_edges.fetch_add(1);
            }
            if (benched) continue;
            g_dog.accept(msg.cmd, now_ms);
        }

        if (benched) {
            // Keep the attitude filter running while benched. It is a
            // complementary filter with a ~2 s time constant, so it needs to
            // have been watching gravity for a while before its output means
            // anything -- and the instant `run` is typed, the very first tick
            // feeds `up` to the policy. Letting the estimate converge only
            // AFTER the robot is already walking is exactly backwards. The
            // IMU is on its own I2C bus, so this touches nothing the CLI owns.
            // The sampler task keeps the filter running; drain its gyro
            // accumulator so the first armed tick averages a fresh window.
            {
                imu::Sample warm{};
                takeImu(warm);
            }
            // The pack guard watches the bench too (issue #109), on the INA219
            // alone: the bench's servo reading is one servo once a second, and
            // none at all on power lite with the rail off. Nothing moves here;
            // a trip latches straight to SAFE (no crouch to ride benched, so no
            // landing window), and a latched guard refuses the rail, a home and
            // the next arm (it lands at once and goes limp), as after an armed
            // trip. No pack reading (no chip, USB power): the guard holds.
            g_batt.benchUpdate(battguard::inputDv(0, pack_mv), now_ms);
            continue;
        }

        const linkproto::LinkState state = g_dog.state(now_ms);

        // -- sense ---------------------------------------------------------
        const int64_t t_read0 = esp_timer_get_time();
        const uint32_t faults = readJoints(obs::kControlDt);
        const int64_t t_read1 = esp_timer_get_time();
        // Publish the measured pose for the mirror-mode beacon (shared.h
        // g_joint_pose) -- every armed tick, LIVE or limp, because the pose
        // matters most when the link is RELAX/ESTOP and the robot is doing
        // its own thing. A faulted servo's entry is its last good angle
        // (readJoints holds it); `faults` says which, and rides the same
        // beacon. One 40-byte copy and a release store; lands in us_other.
        // Stamped with the middle of the bus read: the servos are polled one
        // after another, so the mean sample instant is the honest one. Every
        // bus joint, bus order; an unfitted servo stays 0.
        g_joint_pose.publish(g_qbus, g_ticks, (t_read0 + t_read1) / 2);
        // read() == false means "no new report this tick"; the contract
        // (imu/imu.h) is that the caller REUSES the previous sample. Holding
        // it in a static and only overwriting on a successful read is that
        // reuse -- a fresh `Sample{}` per tick would feed the policy
        // up = (0,0,0), which reads as a torso in freefall on its side and is
        // an observation training never produced. Harmless under StubImu
        // (always true), live the moment a real driver lands.
        static imu::Sample s_held{{0.0f, 0.0f, 1.0f}, {0.0f, 0.0f, 0.0f}, 0,
                                  false};
        uint32_t imu_age_ms = UINT32_MAX;       // no sample at all: lost
        {
            imu::Sample fresh{};
            if (takeImu(fresh, &imu_age_ms)) s_held = fresh;
        }
        const imu::Sample& s = s_held;
        const int64_t t_imu1 = esp_timer_get_time();

        // Pack voltage: register 62 rides in on the servo feedback, already in
        // g_fb every tick, so the guard is fed every tick and does its own
        // debouncing in ticks. The INA219's reading (pack_mv, above) joins it:
        // the guard takes the LOWER of the two, or whichever there is
        // (battguard/pack.h inputDv), so it trips no later than on the servos
        // alone and a dead bus no longer blinds it.
        // 0 == "no servo answered", which the guard must not read as 0 volts.
        uint8_t fresh_dv = 0;
        for (int b = 0; b < obs::kNumBusJoints; ++b) {
            if (g_fb_ok[b]) { fresh_dv = g_fb[b].voltage_dv; break; }
        }
        if (fresh_dv != 0) vbat_dv = fresh_dv;
        g_batt.update(battguard::inputDv(fresh_dv, pack_mv), now_ms);

        // -- fall detection ------------------------------------------------
        // fallguard::Detector, Motion::kPolicy: up_z below cos 45 deg for
        // 200 ms (fallguard.h has the table and why). The hardware analogue of
        // the sim's "episode over" is torque off -- but earlier than the sim's
        // own line (linkproto::kFallUpZ = 0.4, 66 deg, which stays the training
        // episode end): holding torque from 45 down to 66 deg only grinds the
        // servos into the floor. Debounced so a footfall transient cannot trip
        // it; the StubImu pins up_z to 1.0, so it can never trip there, and an
        // arm on the stub is refused unless forced (imu::armCheck).
        //
        // A fall ends the run OUTRIGHT: the latch trips, this tick still
        // reports FALLEN and goes limp below, and the mode request benches
        // the loop from the next tick. There is no auto-clear HERE -- the old
        // one (righted ~2 s + ENABLE off) re-engaged torque while the robot was
        // in the operator's hands on 2026-08-30 and twice on 08-31. Instead the
        // fall is handed to the bench Detector (g_armed_falls): once benched,
        // the same pick-up rule as a bench fall (upright < 25 deg and still for
        // 1 s) runs a slow `home` that ENDS RELEASED -- never an arm. Re-arming
        // is deliberate: a fresh wireless ARM edge or a tethered `run`, both of
        // which pass through the arm handover above, where the latch resets
        // (user directive 2026-08-31).
        //
        // A get-up build works lying down: until it stands, its own guard judges it against its
        // reference (getup.h) and a failed get-up ends exactly as a fall does.
        if (!g_fall.fallen()) {
            const uint32_t now_ms32 = static_cast<uint32_t>(t0 / 1000);
            // An IMU that has stopped answering: the rules below would judge the attitude it last gave,
            // which looks as good as ever. So it goes first. The run ends as a fall does, before any
            // torque if it has only just been armed.
            const bool silent = imu::lost(s.valid, imu_age_ms);
            bool fell = silent;
            if (silent) g_fall.latch(fallguard::Motion::kPolicy, fallguard::tiltDeg(s.up));
            if constexpr (getup::kFitted) {
                const getup::Event ge = silent ? getup::Event::kNone
                                               : getupGuard(s, static_cast<uint32_t>(kTickUs / 1000));
                if (ge != getup::Event::kNone) getupNote(static_cast<uint8_t>(ge));
                if (getup::failed(ge)) {
                    g_fall.latch(fallguard::Motion::kPolicy, fallguard::tiltDeg(s.up));
                    fell = true;
                }
            }
            if (!silent && (!getup::kFitted || g_getup.stood())) {
                fell = g_fall.update(fallguard::Motion::kPolicy, s.valid, s.up, s.gyro, now_ms32) ==
                       fallguard::Event::kFell;
            }
            if (fell) {
                g_armed_fall_imu_ms.store(s.valid ? imu_age_ms : UINT32_MAX);
                g_arm_result.store(static_cast<uint8_t>(
                    linkproto::ArmResult::kDisarmedFall));
                g_armed_fall_tilt_deg.store(g_fall.fallTiltDeg());
                g_armed_falls.fetch_add(1);
                g_mode_request.store(Mode::kBench);
            }
        }

        // -- operator stop (linkproto::kFlagStop; shared.h g_op_stops) ------
        // Out of band: no latch or watchdog saw the frame, so nothing another
        // sender does can undo it. HARD (kFlagEstop too): torque off on this
        // tick and the run is over. SOFT: the policy never runs again; the
        // servos hold where they are, torque on, and the run is over.
        {
            const uint32_t stops = g_op_stops.load();      // stops, then estops
            const uint32_t estops = g_op_estops.load();
            if (stops != g_stops_seen && g_fall.fallen()) {
                // Fallen this tick: already limp and benching, and the beacon
                // must keep saying FALL. Nothing to add.
                g_stops_seen = stops;
                g_estops_seen = estops;
            } else if (stops != g_stops_seen) {
                const bool hard = estops != g_estops_seen;
                g_stops_seen = stops;
                g_estops_seen = estops;
                if (hard) {
                    releaseAll();
                    g_shaper.invalidate();
                    g_limiter.invalidate();
                    g_arm_result.store(static_cast<uint8_t>(linkproto::ArmResult::kDisarmedStop));
                    g_mode_request.store(Mode::kBench);
                    recordFlight(t0, t_read0, t_read1, state, s, 0, nullptr, vbat_dv);
                } else {
                    const int nwr = writeHoldHere();
                    holdAndDisarm(linkproto::ArmResult::kDisarmedStop, kHoldTripOperator, 0.0f, -1);
                    recordFlight(t0, t_read0, t_read1, state, s, nwr, nullptr, vbat_dv);
                }
                publish(state, faults, s.up, vbat_dv,
                        static_cast<uint32_t>(esp_timer_get_time() - t0));
                continue;
            }
        }

        // -- safety --------------------------------------------------------
        // The pack guard outranks the link: an operator holding a live command
        // cannot keep the robot walking on a flat pack, and once the guard has
        // released torque nothing here re-engages it (the state is latched
        // inside the guard, so the `if (!g_torque_on) engageAll()` below is
        // unreachable while it holds). The fall latch ranks between the two:
        // above every link state (a downed robot must say so, not "LIVE"),
        // below the pack (a flat pack is the rarer, costlier message).
        const bool batt_limp = g_batt.torqueMustRelease();
        const linkproto::LinkState rep_state =
            g_batt.latched()
                ? (batt_limp ? linkproto::LinkState::kLowBattSafe
                             : linkproto::LinkState::kLowBattLand)
                : (g_fall.fallen() ? linkproto::LinkState::kFallen : state);
        const bool limp = (batt_limp || g_fall.fallen() ||
                           state == linkproto::LinkState::kRelax ||
                           state == linkproto::LinkState::kEstop);
        if (limp) {
            if (g_torque_on) releaseAll();
            // Torque is off, so the joints go wherever gravity and the
            // operator put them; the shaper must reseed from MEASURED q on
            // re-engage or the first shaped target would be a jump.
            g_shaper.invalidate();
            g_limiter.invalidate();
            // The command slew restarts at the stand too: torque can come back without a re-arm
            // (a link E-stop cleared by a disabled frame, a RELAX ended by a fresh frame), and a
            // slew still holding the pre-limp walk would hand the policy that walk while the
            // operator commands a stand. A no-op with the slew off.
            g_cmd_slew.reset();
            // Nor does a walk: torque that comes back finds a robot somebody has moved. The reference,
            // its start hold, the policy's history and the takeover ramp all begin again.
            if constexpr (walkref::kFitted) {
                g_walk.stop();
                g_heading.reset();
                memset(g_prev_action, 0, sizeof g_prev_action);
                g_primed = false;
                g_ramp_ticks = 0;
                g_ramp_held = false;
                for (int b = 0; b < obs::kNumBusJoints; ++b) g_hold_valid[b] = false;
            }
            // A get-up does not resume where it was cut: the next engage starts one afresh, from
            // however the robot then lies.
            if constexpr (getup::kFitted) {
                g_getup.stop();
                memset(g_prev_action, 0, sizeof g_prev_action);
                g_primed = false;
                g_ramp_ticks = 0;
                g_ramp_held = false;
            }
            // Power lite: limp means the rail goes, and that ends the run. Coming
            // back from RELAX or a link E-stop would mean re-powering by itself, and
            // the servos would come up reset; so the way back is a fresh arm. The
            // next tick is the bench handover. A fall has benched and said why.
            if constexpr (rail::kFitted) {
                rail::dropFromCtrl(railguard::limpWhy(batt_limp, g_fall.fallen(),
                                                      state == linkproto::LinkState::kRelax));
                if (batt_limp || !g_fall.fallen()) {
                    g_arm_result.store(static_cast<uint8_t>(linkproto::ArmResult::kRailDown));
                    g_mode_request.store(Mode::kBench);   // toward bench only: shared.h
                }
            }
            recordFlight(t0, t_read0, t_read1, rep_state, s, 0, nullptr, vbat_dv);
            publish(rep_state, faults, s.up, vbat_dv,
                    static_cast<uint32_t>(esp_timer_get_time() - t0));
            continue;
        }
        // A get-up starts lying on the back or the front, as trained; from anywhere else the run ends
        // here, before any torque.
        if constexpr (getup::kFitted) {
            if (!g_getup.running() &&
                (!s.valid || g_getup.begin(getup::kReference, s.quat) == getup::Start::kNone)) {
                getupNote(kGetupRefused);
                releaseAll();
                g_arm_result.store(static_cast<uint8_t>(linkproto::ArmResult::kDisarmedStop));
                g_mode_request.store(Mode::kBench);
                recordFlight(t0, t_read0, t_read1, rep_state, s, 0, nullptr, vbat_dv);
                publish(rep_state, faults, s.up, vbat_dv,
                        static_cast<uint32_t>(esp_timer_get_time() - t0));
                continue;
            }
        }
        if (!g_torque_on) engageAll();

        // -- observe -------------------------------------------------------
        // Full 7-wide ext_cmd vector off the link (vx, vy, wz, crouch,
        // lift, foot_dx, foot_dz); classic 14 B frames decode with the
        // extras at trained defaults, so nothing changes for old senders.
        float cmd7[7];
        g_dog.commandExt(now_ms, cmd7);
        // The command slew: the link's (vx, vy, wz) -- the watchdog's stand on a lost link
        // included, so with a slew-trained run a lost link ramps to the stand -- moves toward the
        // policy at the trained rates. Off (no rates): cmd7 untouched. Disarm, fall, E-stop and
        // flail paths act above/below this and are not delayed by it.
        g_cmd_slew.step(cmd7[0], cmd7[1], cmd7[2]);
        cmd7[0] = g_cmd_slew.vx();
        cmd7[1] = g_cmd_slew.vy();
        cmd7[2] = g_cmd_slew.wz();
        obs::Inputs in{};
        // ext_cmd channel layout (walker_env.set_command): vx, vy, wz, crouch,
        // lift, foot_dx, foot_dz -- defaults (0,0,0,1,0,0,0).
        in.cmd[0] = g_batt.latched() ? 0.0f : cmd7[0];
        if (obs::kNumCmd > 1) in.cmd[1] = g_batt.latched() ? 0.0f : cmd7[1];
        in.cmd[2] = g_batt.latched() ? 0.0f : cmd7[2];
        // Crouch height: the LOWER of the link's command and the pack
        // guard's ramp -- the guard trips toward walker_env's
        // crouch_range[0], the lowest stance the policy trained to hold,
        // and a link asking for a deeper crouch than the guard allows is
        // still inside the trained band (both clamp at kCrouchMin).
        if (obs::kNumCmd > 3) {
            const float bg = g_batt.crouch();
            in.cmd[3] = cmd7[3] < bg ? cmd7[3] : bg;
        }
        if (obs::kNumCmd > 4) in.cmd[4] = g_batt.latched() ? 0.0f : cmd7[4];
        if (obs::kNumCmd > 5) in.cmd[5] = g_batt.latched() ? 0.0f : cmd7[5];
        if (obs::kNumCmd > 6) in.cmd[6] = g_batt.latched() ? 0.0f : cmd7[6];
        // A get-up is trained at the stand command and makes its own phase (below): nothing the
        // link commands but the crouch channel gets through.
        if constexpr (getup::kFitted) {
            for (int i = 0; i < obs::kNumCmd; ++i) {
                if (i != 3) in.cmd[i] = 0.0f;
            }
        }
        // Frozen command channels (policy/mlp.h pinFrozen; docs/sil-harness.md
        // finding 2): a channel the deployed run never saw move -- e.g. the
        // crouch of a run trained at crouch 1 only, or lift/foot on a walk
        // policy -- is fed exactly its trained value, whatever the link or
        // the pack guard's landing ramp asks for. Anything else would land
        // ~1e6 sigma out at the first layer. Before the clock gate, so the
        // gate sees what the policy sees. Mirrored in sil_lib.cpp.
        policy::pinFrozen(obs::kOffCmd, obs::kNumCmd, in.cmd);
        // A walk around the reference starts from a stand: no walking command until the robot has stood
        // 1.2 s after the takeover ramp (walkref/player.h).
        if constexpr (walkref::kFitted) g_walk.gate(g_ramp_ticks >= kArmRampTicks, in.cmd);
        // Flail walk recovery: once a trip during a walk has engaged it, the
        // policy is fed the stand on every locomotion/step channel (vx, vy,
        // wz, lift, foot offsets -> 0; crouch untouched, so the pack guard's
        // ramp still rules it), for the rest of the run. The policy itself
        // keeps running: it is the IMU-in-the-loop controller.
        g_walkrec.tick(walkCmd(in.cmd), static_cast<uint32_t>(kTickUs / 1000));
        if (g_walkrec.standOverride()) {
            const float keep = 1.0f - g_walkrec.overrideFrac();
            static constexpr int kWalkCh[] = {0, 1, 2, 4, 5, 6};
            for (const int k : kWalkCh) {
                if (k < obs::kNumCmd) in.cmd[k] *= keep;
            }
            policy::pinFrozen(obs::kOffCmd, obs::kNumCmd, in.cmd);
        }
        // Heading hold (heading_hold.h): while a walk is commanded and no recovery has taken
        // the command to the stand, steer the fused heading back to where the walk began
        // (advanced by any commanded turn). The policy sees body rates, never its heading.
        {
            // A wall reaction turns the robot away on purpose: the hold lets go and takes the heading
            // the reaction ends at.
            const bool walking = walkCmd(in.cmd) && !g_walkrec.standOverride() &&
                                 g_heading_on.load() && s.valid &&
                                 !(walkref::kFitted && g_walk.reacting());
            g_heading.setGain(g_heading_k.load());
            const float corr = g_heading.update(flailguard::HeadingHold::yawOf(s.quat), in.cmd[2],
                                                walking, static_cast<float>(kTickUs) * 1e-6f);
            if (corr != 0.0f) {
                float w = in.cmd[2] + corr;
                if (w > 1.0f) w = 1.0f;          // the trained turn range (cmd_w_range 1.0)
                if (w < -1.0f) w = -1.0f;
                in.cmd[2] = w;
            }
            g_heading_err.store(g_heading.error());
            g_heading_corr.store(corr);
        }
        const float vx = in.cmd[0];
        const float vy = obs::kNumCmd > 1 ? in.cmd[1] : 0.0f;
        const float wz = in.cmd[2];
        const float lift = obs::kNumCmd > 4 ? in.cmd[4] : 0.0f;
        // The gait clock (obs::tickGaitClock, shared with sil_lib.cpp): the
        // speed clock under a locomotion command (kSpeedClock, 2026-09-08:
        // cadence follows the commanded planar speed exactly as in
        // training). At a plain stand -- training's gate, no locomotion
        // command AND no lift -- a clock_stand_freeze run always holds (it
        // must see the frozen clock here too, or the stand obs oscillate in
        // a way training never produced); any other run follows the
        // `standclock` option (shared.h g_stand_clock; default: as trained).
        const float phase_was = g_clock.phase();
        obs::tickGaitClock(g_clock, in.cmd,
                           static_cast<obs::StandClock>(g_stand_clock.load()),
                           g_stand_phase.load());

        memcpy(in.q, g_q, sizeof g_q);
        memcpy(in.dq, g_dq, sizeof g_dq);
        memcpy(in.up, s.up, sizeof in.up);
        if constexpr (getup::kFitted) {
            g_getup.up(s.quat, in.up);       // in the trained start's heading (getup.h)
            in.cmd[getup::kPhaseCmd] = g_getup.phase();
        }
        memcpy(in.gyro, s.gyro, sizeof in.gyro);
        {
            const uint32_t fz = g_obs_freeze.load();
            if (fz & kObsFreezeUp) { in.up[0] = 0.0f; in.up[1] = 0.0f; in.up[2] = 1.0f; }
            if (fz & kObsFreezeGyro) { in.gyro[0] = in.gyro[1] = in.gyro[2] = 0.0f; }
            const float gg = g_obs_gyro_gain.load();
            if (gg != 1.0f) { for (int i = 0; i < 3; ++i) in.gyro[i] *= gg; }
            if (fz & kObsFreezeDq) { for (int i = 0; i < obs::kNumJoints; ++i) in.dq[i] = 0.0f; }
        }
        memcpy(in.prev_action, g_prev_action, sizeof g_prev_action);
        // The env a walking reference was trained in advances its clock at the END of a tick: the policy
        // and the reference both see the phase from before this tick's advance (walkref/player.h).
        in.phase = walkref::kFitted ? phase_was : g_clock.phase();
        const int64_t t_obs0 = esp_timer_get_time();
        obs::assembleFrame(in, g_frame);
        if (!g_primed) {
            g_hist.fill(g_frame);
            g_primed = true;
        }
        g_hist.build(g_frame, g_obs);

        // -- act -----------------------------------------------------------
        const int64_t t_obs1 = esp_timer_get_time();
        policy::forward(g_obs, g_action);
        const int64_t t_net1 = esp_timer_get_time();
        g_hist.push(g_frame);
        memcpy(g_prev_action, g_action, sizeof g_prev_action);

        float angle[obs::kNumJoints];
        if constexpr (walkref::kFitted) {
            walkTick(in, s);
            g_walk.target(g_action, angle, g_walkref.zero_action.load());
        } else if constexpr (getup::kFitted) {
            g_getup.target(g_action, angle);     // the reference plus the residual
        } else {
            obs::actionToAngles(g_action, angle);
        }
        // The RAW targets, before the shaper and the ramp: the flail guard's
        // chatter criterion judges these (the shaper would hide it), and the
        // flight record keeps them as the nominal targets.
        memcpy(g_raw_angle, angle, sizeof g_raw_angle);

        // -- shape (see g_shaper above; docs/firmware-design.md) -------------
        const float shape_hz = g_shape_hz.load();
        if (shape_hz > 0.0f) {
            if (shape_hz != g_shaper.poleHz()) {
                g_shaper.setPole(shape_hz, obs::kControlDt);
            }
            if (!g_shaper.primed()) g_shaper.reset(g_q);   // measured, no jump
            g_shaper.update(angle, angle);
        } else {
            g_shaper.invalidate();      // re-enable reseeds from measured q
        }

        // -- takeover ramp (issue #29; rationale at kArmRampMs above) --------
        if (g_ramp_ticks < kArmRampTicks) {
            if (!g_ramp_held) {
                memcpy(g_ramp_hold, g_q, sizeof g_ramp_hold);
                g_ramp_held = true;
            }
            ++g_ramp_ticks;
            const float r = static_cast<float>(g_ramp_ticks) /
                            static_cast<float>(kArmRampTicks);
            for (int i = 0; i < obs::kNumJoints; ++i) {
                angle[i] = g_ramp_hold[i] + r * (angle[i] - g_ramp_hold[i]);
            }
        }

        // -- stance trim on the gait clock (`trim policy on`; g_ptrim above) ----
        // After the shaper and the ramp, before the limiter (which then bounds it too), as in
        // training. Only once the ramp is done: the takeover is the measured pose's, not the trim's.
        if (g_ptrim_run && g_ramp_ticks >= kArmRampTicks && g_ptrim_il >= 0 && g_ptrim_ir >= 0) {
            const gaitplay::Support sup = gaitplay::supportFromPhase(in.phase, gaitplay::clockWalking(in.cmd, obs::kNumCmd, obs::kStandBand));
            balance::SupportIn sin_;
            sin_.stance = sup.stance;
            sin_.progress = sup.progress;
            sin_.lowering = sup.lowering;
            float roll = NAN;
            if (s.valid) balance::rollFromUp(s.up, &roll);
            balance::StepReport rep;
            g_ptrim_drv.step(sin_, roll, obs::kControlDt, &rep);
            if (g_ptrim.engaged()) {
                angle[g_ptrim.side() == 'L' ? g_ptrim_il : g_ptrim_ir] += g_ptrim.hipJoint();
            }
            if (g_ptrim_drv.residualSide() != 0) {      // the last chain's fade, on its own hip
                angle[g_ptrim_drv.residualSide() == 'L' ? g_ptrim_il : g_ptrim_ir] += g_ptrim_drv.residualHip();
            }
            g_ptrim_tl.store(g_ptrim.learned('L'));
            g_ptrim_tr.store(g_ptrim.learned('R'));
            g_ptrim_hike.store(g_ptrim.hike());
            g_ptrim_side.store(g_ptrim.side());
        }
        g_ptrim_state.store(static_cast<uint8_t>(g_ptrim.state()));

        // -- limit (see g_limiter above; docs/firmware-design.md) ------------
        // Read live every tick, like the shape pole. Last before the goal
        // ticks, so it bounds whatever the shaper and the ramp produced.
        const float lim_cfg[3] = {g_limit_vmax.load(), g_limit_amax.load(),
                                  g_limit_jmax.load()};
        const bool limiting = lim_cfg[0] > 0.0f && lim_cfg[1] > 0.0f;
        if (limiting) {
            if (lim_cfg[0] != g_limit_cfg[0] || lim_cfg[1] != g_limit_cfg[1] ||
                lim_cfg[2] != g_limit_cfg[2]) {
                g_limiter.configure(lim_cfg[0] * obs::kDegToRad,
                                    lim_cfg[1] * obs::kDegToRad,
                                    lim_cfg[2] * obs::kDegToRad,
                                    obs::kControlDt);
                memcpy(g_limit_cfg, lim_cfg, sizeof g_limit_cfg);
            }
            if (!g_limiter.primed()) g_limiter.reset(g_q);   // measured, at rest
            g_limiter.update(angle, angle, g_limit_vel);
        } else {
            g_limiter.invalidate();     // re-enable reseeds from measured q
        }

        // -- flail guard (components/flailguard) -----------------------------
        // Judges what this tick is about to WRITE (pose), the raw targets
        // (chatter) and the torso (rate, tilt -- the real IMU, not the
        // obsfreeze'd copy). A trip at the stand: nothing of the policy is
        // written, the servos freeze where they are with torque ON, and the
        // run ends. A trip during a walk (WalkRecovery): the policy keeps
        // running with its command taken to the stand, the guard pauses for
        // its grace window -- judging tilt alone (kGraceLimits) -- then judges
        // the stand from fresh filters on every criterion.
        // A get-up is judged once it is up and its reference is over, against the pose it then holds
        // (the reference's last frame).
        const bool flail_judges = !getup::kFitted || (g_getup.stood() && g_getup.ended());
        if (g_flail_on.load() && g_walkrec.graceJustEnded()) g_flail.reset();
        if (g_flail_on.load() && flail_judges) {
            flailguard::Input fin;
            fin.n = obs::kNumJoints;
            fin.target = angle;
            fin.raw = g_raw_angle;
            fin.stand = getup::kStand;       // kJointDefault, except for a get-up
            if constexpr (walkref::kFitted) fin.stand = g_walk_stand;   // the reference's stand
            fin.pose_limit = g_flail_limit;
            // The plain stand: the same gate as the clock freeze above, plus
            // crouch at 1 and the foot offsets at 0 (all after pinFrozen).
            const auto cmd_at = [&in](int i, float dflt) {
                return i < obs::kNumCmd ? in.cmd[i] : dflt;
            };
            fin.stand_cmd = fabsf(vx) <= obs::kStandBand && fabsf(vy) <= obs::kStandBand &&
                            fabsf(wz) <= obs::kStandBand &&
                            fabsf(lift) < 0.5f && fabsf(cmd_at(3, 1.0f) - 1.0f) <= 0.05f &&
                            (getup::kFitted || fabsf(cmd_at(5, 0.0f)) <= 0.005f) && fabsf(cmd_at(6, 0.0f)) <= 0.005f;
            // After a stop the reference finishes its step and centres the sway (at most ~1 s): a stand
            // only from there.
            if constexpr (walkref::kFitted) fin.stand_cmd = fin.stand_cmd && g_walk.standing();
            fin.pose_armed = g_ramp_ticks >= kArmRampTicks;
            // The stop grace (flailguard.h, `flail stopgrace`; 0 = off, the boot state).
            fin.pose_grace_ms = g_flail_stop_grace_ms.load();
            fin.clock_coasting = g_clock.phase() != phase_was &&
                static_cast<obs::StandClock>(g_stand_clock.load()) == obs::StandClock::kCoast;
            fin.walking = g_walkrec.walkingRecent();
            fin.imu_valid = s.valid;
            fin.up = s.up;
            fin.gyro = s.gyro;
            const bool full = g_walkrec.judging();
            flailguard::Detector& det = full ? g_flail : g_flail_grace;
            const flailguard::Trip trip =
                det.update(fin, static_cast<uint32_t>(kTickUs / 1000));
            // A tilt trip after a pose trip the stop grace deferred holds, as the second trip
            // of the run it would have been without the grace.
            const bool second = trip == flailguard::Trip::kTilt && g_flail.poseDeferred();
            if (trip != flailguard::Trip::kNone && full && !second && g_walkrec.onTrip()) {
                g_flail_grace.reset();                  // the grace judges tilt from fresh
                g_flail_walk_trip.store(static_cast<uint8_t>(trip));
                g_flail_walk_value.store(g_flail.tripValue());
                g_flail_walk_recovers.fetch_add(1);     // housekeeping logs it
            } else if (trip != flailguard::Trip::kNone) {
                const int nwr = writeHoldHere();
                holdAndDisarm(linkproto::ArmResult::kDisarmedFlail, static_cast<uint8_t>(trip),
                              det.tripValue(), det.tripJoint());
                recordFlight(t0, t_read0, t_read1, rep_state, s, nwr, &in, vbat_dv);
                publish(rep_state, faults, s.up, vbat_dv,
                        static_cast<uint32_t>(esp_timer_get_time() - t0));
                continue;
            }
        }

        if constexpr (getup::kFitted) g_getup.advance();

        for (int i = 0; i < obs::kNumJoints; ++i) {
            g_target_steps[i] = obs::angleToSteps(i, angle[i], g_cal);
            // g_fb[b].position holds the last reply from that servo; a joint
            // that has never answered reads 0, the error saturates and the
            // speed clamps to max -- exactly the legacy behaviour.
            g_target_speed[i] =
                limiting ? obs::limitGoalSpeedSteps(g_limit_vel[i])
                         : obs::goalSpeedSteps(g_target_steps[i],
                                               g_fb[obs::policyToBus(i)].position);
        }
        // The goals in force until the next tick, for the reference's stand calibration.
        if constexpr (walkref::kFitted) {
            float goal[obs::kNumJoints];
            for (int i = 0; i < obs::kNumJoints; ++i) goal[i] = obs::stepsToAngle(i, g_target_steps[i], g_cal);
            g_walk.wrote(goal);
        }
        // One SYNC WRITE over the fitted bus: the policy's targets, and a
        // hold at the takeover pose for every fitted servo it does not
        // drive. A held servo that has not answered since the arm is left
        // off the frame rather than sent a guess.
        int nwr = 0;
        for (int k = 0; k < g_nfit; ++k) {
            const int b = g_fit_bus[k];
            const int j = g_fit_pol[k];
            int32_t steps = 0;
            if (j >= 0) {
                steps = g_target_steps[j];
                g_wr_speed[nwr] = g_target_speed[j];
            } else {
                if (!g_hold_valid[b] && g_fb_ok[b]) {
                    g_hold_steps[b] = g_fb[b].position;
                    g_hold_valid[b] = true;
                }
                if (!g_hold_valid[b]) continue;
                steps = g_hold_steps[b];
                const int h = obs::heldIndexOfBus(b);
                if (h >= 0) {
                    // A servo the deployed run HOLDS at a trained target
                    // (obs_spec.h kHeldTarget, plant frame like the
                    // calibration: the robot's neck, its arms folded 15 deg
                    // forward): reached from the takeover pose along the
                    // same ramp as the policy's joints, then held there.
                    float tgt = obs::kHeldTarget[h];
                    if (tgt < kMechLo[b]) tgt = kMechLo[b];
                    if (tgt > kMechHi[b]) tgt = kMechHi[b];
                    const int32_t goal = obs::busAngleToStepsRaw(b, tgt, g_cal);
                    const float r =
                        g_ramp_ticks >= kArmRampTicks
                            ? 1.0f
                            : static_cast<float>(g_ramp_ticks) /
                                  static_cast<float>(kArmRampTicks);
                    steps = g_hold_steps[b] +
                            static_cast<int32_t>(lrintf(
                                r * static_cast<float>(goal - g_hold_steps[b])));
                }
                g_wr_speed[nwr] = obs::goalSpeedSteps(steps, g_fb[b].position);
            }
            g_wr_id[nwr] = g_fit_id[k];
            g_wr_steps[nwr] = steps;
            ++nwr;
        }
        const int64_t t_wr0 = esp_timer_get_time();
        if (g_bus && nwr > 0) {
            if (shape_hz > 0.0f || limiting) {
                g_bus->syncWritePositions(g_wr_id, g_wr_steps, g_wr_speed,
                                          static_cast<size_t>(nwr));
            } else {
                g_bus->syncWritePositions(g_wr_id, g_wr_steps,
                                          static_cast<size_t>(nwr));
            }
        }
        const int64_t t_wr1 = esp_timer_get_time();

        // -- dump ----------------------------------------------------------
        // The observation instrument (obs_dump.h). Deliberately last, after
        // the servos already have this tick's targets: it is a diagnostic and
        // must never sit between sensing and acting. Off it is one relaxed
        // load; on it is ~350 bytes of copy, which lands in `us_other` rather
        // than in any of the budgeted phase lines above.
        if (g_obs_dump.enabled()) g_obs_dump.publish(in, g_frame, g_ticks);
        recordFlight(t0, t_read0, t_read1, rep_state, s, nwr, &in, vbat_dv);

        // -- account -------------------------------------------------------
        const uint32_t took =
            static_cast<uint32_t>(esp_timer_get_time() - t0);
        if (took > static_cast<uint32_t>(kTickUs)) ++g_late;
        if (took > kOverrunUs) {
            // Two periods in one tick means we are not in control any more.
            releaseAll();
        }
        const uint32_t us_read = static_cast<uint32_t>(t_read1 - t_read0);
        const uint32_t us_imu = static_cast<uint32_t>(t_imu1 - t_read1);
        const uint32_t us_obs = static_cast<uint32_t>(t_obs1 - t_obs0);
        const uint32_t us_net = static_cast<uint32_t>(t_net1 - t_obs1);
        const uint32_t us_write = static_cast<uint32_t>(t_wr1 - t_wr0);
        g_telemetry.us_read.store(us_read);
        g_telemetry.us_imu.store(us_imu);
        g_telemetry.us_obs.store(us_obs);
        g_telemetry.us_net.store(us_net);
        g_telemetry.us_write.store(us_write);
        g_telemetry.us_other.store(
            took > (us_read + us_imu + us_obs + us_net + us_write)
                ? took - (us_read + us_imu + us_obs + us_net + us_write)
                : 0u);
        publish(rep_state, faults, s.up, vbat_dv, took);
    }
}

}  // namespace

std::atomic<bool> g_cal_from_nvs{false};
obs::Calibration& calibration() { return g_cal; }

int fittedBusJoints(const obs::Calibration& cal, int* bus_out,
                    uint8_t* id_out) {
    int n = 0;
    for (int b = 0; b < obs::kNumBusJoints; ++b) {
        if (!cal.fitted[b]) continue;
        if (bus_out) bus_out[n] = b;
        if (id_out) id_out[n] = obs::kBusServoId[b];
        ++n;
    }
    return n;
}
battguard::Guard& battGuard() { return g_batt; }

void startCtrlTask(imu::Imu& imu) {
    g_imu = &imu;
    memset(g_prev_action, 0, sizeof g_prev_action);
    memset(g_q, 0, sizeof g_q);
    memset(g_dq, 0, sizeof g_dq);
    g_vel.reset(g_q);
    for (int i = 0; i < obs::kNumJoints; ++i) {
        g_flail_limit[i] = flailguard::poseLimitDeg(obs::kJointNames[i]) / 57.29578f;
    }

    if constexpr (walkref::kFitted) walkref::standPose(g_walk_stand);

    // Highest application priority, pinned to core 1. WiFi/LwIP stay on core 0
    // by IDF default, so nothing they do can preempt this.
    g_task = xTaskCreateStaticPinnedToCore(
        ctrlTask, "ctrl", kStackWords, nullptr, configMAX_PRIORITIES - 2,
        g_stack, &g_tcb, 1);

    const esp_timer_create_args_t args = {
        .callback = &onTick,
        .arg = nullptr,
        .dispatch_method = ESP_TIMER_TASK,
        .name = "tick",
        .skip_unhandled_events = true,
    };
    esp_timer_create(&args, &g_tick_timer);
    esp_timer_start_periodic(g_tick_timer, kTickUs);
}

}  // namespace robot
