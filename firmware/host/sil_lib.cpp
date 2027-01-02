// libctrl_sil -- the software-in-the-loop control library (docs/sil-harness.md).
//
// This file is glue and nothing else. Every decision the robot makes is made
// by code that is compiled from the components verbatim:
//
//   obs::stepsToAngle / stepsPerSecToRadPerSec   the calibration maps
//   obs::assembleFrame / History / GaitClock     the observation
//   policy::forwardNet                           the network (same arithmetic
//                                                as the on-target forward())
//   obs::actionToAngles / angleToSteps           the actuation map
//
// The tick sequencing below is a line-by-line mirror of main/ctrl_task.cpp's
// non-limp path: advance the gait clock, assemble the frame, refill the ring
// on the first tick after a reset, build the obs, run the policy, THEN push
// the frame and latch prev_action. Getting that order wrong shifts the history
// by one tick and is invisible in a unit test of any single piece, which is
// why the whole path is exercised here instead.
//
// Deliberately NOT mirrored (they have no meaning without hardware): the bus
// transaction, the IMU driver, the battery guard, the link watchdog and the
// torque state machine. docs/sil-harness.md scopes those out; the watchdog's
// hold-last-target behaviour is a harness-side test (pyramid item 4).
#include "sil.h"

#include <math.h>
#include <stdio.h>
#include <string.h>

#include <string>

#include "balance/roll_pi.h"
#include "balance/stance_trim.h"
#include "fallguard/fallguard.h"
#include "flailguard/flailguard.h"
#include "flailguard/heading_hold.h"
#include "gaitplay/track.h"
#include "getup/deployed.h"
#include "imu/imu.h"
#include "obs/actuation.h"
#include "obs/assembler.h"
#include "obs/obs_spec.h"
#include "policy/mlp.h"
#include "scsbus/registers.h"
#include "sil_net.h"
#include "walkref/deployed.h"

namespace {

// The ABI's widths are the compiled spec's (sil.h); sil_spec() reports each
// one and the python harness refuses a library whose widths are not the ones
// it sized its ctypes structs from. These pin the struct to the spec.
static_assert(sizeof(SilSensors::pos_ticks) ==
                  sizeof(uint16_t) * obs::kNumBusJoints,
              "SilSensors arrays are bus-wide");
static_assert(sizeof(SilSensors::cmd) == sizeof(float) * obs::kNumCmd,
              "SilSensors.cmd is kNumCmd wide");
static_assert(sizeof(SilTargets::action) == sizeof(float) * obs::kActDim,
              "SilTargets.action is kActDim wide");
static_assert(sizeof(SilTargets::obs) == sizeof(float) * obs::kObsDim,
              "SilTargets.obs is kObsDim wide");
static_assert(obs::kActDim == obs::kNumJoints,
              "one action per policy joint (action_map full)");
static_assert(obs::kFrameDim * obs::kHistLen == obs::kObsDim,
              "obs is hist_len frames");

// Slot in the servo-ID-ordered arrays for a given policy joint: its bus
// index (obs/bus_map.h). See the ARRAY ORDER note in sil.h.
inline int slotOf(int joint) { return obs::policyToBus(joint); }

// The goal of a bus slot the policy does not drive: the position sensed on
// the first tick after a reset (ctrl_task holds such a servo where it was
// measured at takeover).
uint16_t g_hold[obs::kNumBusJoints];

bool g_ready = false;
bool g_primed = false;
obs::Calibration g_cal;
obs::History g_hist;
obs::GaitClock g_clock(obs::kGaitFreqHz);
sil::LoadedNet g_net;
float g_gait_hz = obs::kGaitFreqHz;

// The C2 command shaper + goal-speed streaming, the mirror of ctrl_task's
// act path. Shaping defaults ON (kShaperPoleHz), matching the deployed boot
// state, so closed-loop SIL evaluates the policy against the plant the robot
// actually runs.
obs::CommandShaper g_shaper;
float g_shape_hz = obs::kShaperPoleHz;
// The motion limiter, the mirror of ctrl_task's (off at boot, as there).
// No takeover ramp here, so it sits directly after the shaper.
obs::MotionLimiter g_limiter;
float g_limit_deg[3] = {0.0f, obs::kLimitAmaxDeg, obs::kLimitJmaxDeg};
obs::StandClock g_stand_clock = obs::StandClock::kRun;   // ctrl_task g_stand_clock
float g_stand_phase = 3.14159265f;
// The stance trim on the gait clock (sil_set_trim), the mirror of ctrl_task's `trim policy on`:
// after the shaper, before the limiter, from the clock's phase and the trim's lift gate.
balance::StanceTrim g_trim;
balance::TrimDriver g_trim_drv{g_trim};
bool g_trim_on = false;
int g_trim_il = -1, g_trim_ir = -1;
static_assert(obs::kGoalSpeedMax == scsbus::kMaxGoalSpeed,
              "obs's speed ceiling must match the servo's");

float g_prev_action[obs::kActDim];
float g_frame[obs::kFrameDim];
float g_obs[obs::kObsDim];
float g_action[obs::kActDim];

std::string g_error;
std::string g_spec;

void setError(const std::string& s) { g_error = s; }

// -- a get-up around a recorded reference (sil.h SilGetup), ctrl_task's g_getup and its guards --
constexpr uint32_t kTickMs = 20;
constexpr int kRampTicks = 50;            // ctrl_task kArmRampMs
getup::Reference g_reference = getup::kReference;    // its residual can be a run's own (sil_set_getup_residual)
getup::Player g_getup;
fallguard::Detector g_fall;
flailguard::Detector g_flail;
bool g_getup_on = getup::kFitted;     // never true in a build without a reference
int g_getup_state = SIL_GETUP_IDLE;
int32_t g_goal_steps[obs::kNumJoints];    // the last tick's goals (ctrl_task g_target_steps)
bool g_att_set = false;
float g_att[4] = {1.0f, 0.0f, 0.0f, 0.0f};
bool g_ramp_on = false;
int g_ramp_ticks = 0;
float g_ramp_hold[obs::kNumJoints];
uint32_t g_imu_age_ms = 0;            // sil_set_imu_age

// This tick's start, get-up guard and fall guard. false: limp.
bool getupTick(const SilSensors* in) {
    if (g_getup_state > SIL_GETUP_STOOD) return false;
    if (imu::lost(true, g_imu_age_ms)) {
        g_getup_state = SIL_GETUP_IMU_LOST;
        return false;
    }
    if (!g_getup.running()) {
        g_getup_state = g_getup.begin(g_reference, g_att) == getup::Start::kNone
                            ? SIL_GETUP_REFUSED : SIL_GETUP_RUNNING;
        return g_getup_state == SIL_GETUP_RUNNING;
    }
    getup::Event e = g_getup.sense(true, g_att, kTickMs);
    if (e == getup::Event::kNone) {
        float goal[obs::kNumJoints], q[obs::kNumJoints];
        bool fresh[obs::kNumJoints];
        for (int j = 0; j < obs::kNumJoints; ++j) {
            goal[j] = obs::stepsToAngle(j, g_goal_steps[j], g_cal);
            q[j] = obs::stepsToAngle(j, scsbus::signMag(in->pos_ticks[slotOf(j)], 15), g_cal);
            fresh[j] = true;
        }
        e = g_getup.track(goal, q, fresh, kTickMs);
    }
    if (e == getup::Event::kNotFollowing) g_getup_state = SIL_GETUP_NOT_FOLLOWING;
    if (e == getup::Event::kStood) g_getup_state = SIL_GETUP_STOOD;
    if (e == getup::Event::kOffReference) g_getup_state = SIL_GETUP_OFF_REFERENCE;
    if (e == getup::Event::kNotUp) g_getup_state = SIL_GETUP_NOT_UP;
    if (g_getup.stood()) {
        float up[3];
        g_getup.up(g_att, up);
        static uint32_t now_ms = 0;
        now_ms += kTickMs;
        if (g_fall.update(fallguard::Motion::kPolicy, true, up, in->gyro, now_ms) ==
            fallguard::Event::kFell) {
            g_getup_state = SIL_GETUP_FELL;
        }
    }
    return g_getup_state <= SIL_GETUP_STOOD;
}

// -- a walk around the walking reference (sil.h SilWalkref), ctrl_task's g_walk and its guards --
walkref::Player g_walk;
bool g_walk_on = walkref::kFitted;    // never true in a build without the reference
int g_walk_state = SIL_WALKREF_RUNNING;
int g_walk_recovers = 0;
uint32_t g_walk_ms = 0;
uint16_t g_frozen[obs::kNumBusJoints];     // the pose a flail trip holds
flailguard::WalkRecovery g_walkrec;
flailguard::Detector g_flail_grace(flailguard::kGraceLimits);
flailguard::HeadingHold g_heading;
bool g_heading_on = false;

// ctrl_task walkCmd
bool walkCmd(const float* cmd) {
    const auto at = [cmd](int i, float dflt) { return i < obs::kNumCmd ? cmd[i] : dflt; };
    return fabsf(at(0, 0.0f)) > obs::kStandBand || fabsf(at(1, 0.0f)) > obs::kStandBand ||
           fabsf(at(2, 0.0f)) > obs::kStandBand || fabsf(at(4, 0.0f)) >= 0.5f ||
           fabsf(at(5, 0.0f)) > 0.005f || fabsf(at(6, 0.0f)) > 0.005f;
}

// The command the policy sees: the start hold, the flail guard's recovery, the heading hold.
void walkCommand(float* cmd) {
    g_walk.gate(!g_ramp_on || g_ramp_ticks >= kRampTicks, cmd);
    g_walkrec.tick(walkCmd(cmd), kTickMs);
    if (g_walkrec.standOverride()) {
        const float keep = 1.0f - g_walkrec.overrideFrac();
        for (const int k : {0, 1, 2, 4, 5, 6}) {
            if (k < obs::kNumCmd) cmd[k] *= keep;
        }
        policy::pinFrozenNet(g_net.net(), obs::kOffCmd, obs::kNumCmd, cmd);
    }
    if (g_heading_on) {
        const bool walking = walkCmd(cmd) && !g_walkrec.standOverride() && !g_walk.reacting();
        const float corr = g_heading.update(flailguard::HeadingHold::yawOf(g_att), cmd[2], walking,
                                            obs::kControlDt);
        cmd[2] = fmaxf(-1.0f, fminf(1.0f, cmd[2] + corr));
    }
}

void walkReference(const SilSensors* in, const obs::Inputs& inp) {
    walkref::Sensed w;
    memcpy(w.up, inp.up, sizeof w.up);
    memcpy(w.gyro, inp.gyro, sizeof w.gyro);
    memcpy(w.leg_pos, inp.q, sizeof w.leg_pos);
    w.legs_ok = true;
    for (int i = 0; i < 2; ++i) {
        const int b = walkref::kShoulderBus[i];
        w.shoulder[i] = obs::busStepsToAngle(b, scsbus::signMag(in->pos_ticks[b], 15), g_cal);
        w.shoulder_ok[i] = true;
    }
    g_walk.tick(inp.cmd, inp.phase, g_gait_hz, w);
}

// ctrl_task's flail guard on what this tick is about to write. true: it holds, the run is over.
bool walkFlail(const obs::Inputs& inp, const float* angle, const float* raw, bool clock_moved) {
    if (g_walkrec.graceJustEnded()) g_flail.reset();
    float limit[obs::kNumJoints], stand[walkref::kNumLeg];
    for (int j = 0; j < obs::kNumJoints; ++j) {
        limit[j] = flailguard::poseLimitDeg(obs::kJointNames[j]) * obs::kDegToRad;
    }
    walkref::standPose(stand);
    flailguard::Input fin;
    fin.n = obs::kNumJoints;
    fin.target = angle;
    fin.raw = raw;
    fin.stand = stand;
    fin.pose_limit = limit;
    fin.stand_cmd = !walkCmd(inp.cmd) && g_walk.standing();
    fin.pose_armed = !g_ramp_on || g_ramp_ticks >= kRampTicks;
    fin.clock_coasting = clock_moved && g_stand_clock == obs::StandClock::kCoast;
    fin.walking = g_walkrec.walkingRecent();
    fin.imu_valid = true;
    fin.up = inp.up;
    fin.gyro = inp.gyro;
    const bool full = g_walkrec.judging();
    flailguard::Detector& det = full ? g_flail : g_flail_grace;
    const flailguard::Trip trip = det.update(fin, kTickMs);
    if (trip == flailguard::Trip::kNone) return false;
    const bool second = trip == flailguard::Trip::kTilt && g_flail.poseDeferred();
    if (full && !second && g_walkrec.onTrip()) {
        g_flail_grace.reset();
        ++g_walk_recovers;
        return false;
    }
    g_walk_state = SIL_WALKREF_FLAIL;
    return true;
}

void walkReset() {
    g_walk.stop();
    g_walk_state = SIL_WALKREF_RUNNING;
    g_walk_recovers = 0;
    g_walkrec.reset();
    g_flail_grace.reset();
    g_heading.reset();
}

void limpTargets(const SilSensors* in, SilTargets* out) {
    *out = SilTargets{};
    for (int b = 0; b < obs::kNumBusJoints; ++b) out->goal_ticks[b] = in->pos_ticks[b];
    memcpy(out->obs, g_obs, sizeof g_obs);
}

// FNV-1a over a canonical rendering of the generated spec. Any layout drift
// (a reordered frame, a different joint count, a renamed joint, a new command
// channel) changes it, so the python side can pin one number.
uint64_t specHash() {
    char buf[1024];
    int n = snprintf(
        buf, sizeof buf,
        "%s|%s|%s|%d|%d|%d|%d|%d|%d|%d|%d|%d|%d|%d|%d|%d|%d|%d|%d",
        obs::kRunName, obs::kPlantXml, obs::kActionMap, obs::kNumJoints,
        obs::kActDim, obs::kNumCmd, obs::kHistLen, obs::kFrameDim,
        obs::kObsDim, obs::kOffQ, obs::kOffDq, obs::kOffUp, obs::kOffLinVel,
        obs::kOffGyro, obs::kOffPrevAction, obs::kOffHeight, obs::kOffPhase,
        obs::kOffCmd, static_cast<int>(obs::kImuObs));
    if (n < 0) n = 0;
    std::string s(buf, static_cast<size_t>(n));
    for (int j = 0; j < obs::kNumJoints; ++j) {
        snprintf(buf, sizeof buf, "|%s:%d", obs::kJointNames[j],
                 static_cast<int>(obs::kServoId[j]));
        s += buf;
    }
    uint64_t h = 1469598103934665603ull;
    for (char c : s) {
        h ^= static_cast<uint64_t>(static_cast<unsigned char>(c));
        h *= 1099511628211ull;
    }
    return h;
}

void buildSpec() {
    char buf[512];
    g_spec = "{";
    snprintf(buf, sizeof buf,
             "\"sil_abi\":4,\"run\":\"%s\",\"plant\":\"%s\","
             "\"action_map\":\"%s\",\"policy_profile\":\"%s\","
             "\"spec_hash\":\"0x%016llx\",",
             obs::kRunName, obs::kPlantXml, obs::kActionMap,
             obs::kPolicyProfile,
             static_cast<unsigned long long>(specHash()));
    g_spec += buf;
    // sil_abi 2: what the python side needs to replicate the C2 command
    // shaper (three cascaded exact first-order lags) and the goal-speed
    // streaming bit for bit. pole_hz reflects the CURRENT sil_set_shaper
    // state; 0 means shaping off.
    snprintf(buf, sizeof buf,
             "\"shaper\":{\"pole_hz\":%.9g,\"stages\":3,"
             "\"speed_headroom\":%.9g,\"speed_floor\":%d,\"speed_max\":%d},",
             static_cast<double>(g_shape_hz),
             static_cast<double>(obs::kGoalSpeedHeadroom),
             static_cast<int>(obs::kGoalSpeedFloor),
             static_cast<int>(obs::kGoalSpeedMax));
    g_spec += buf;
    if (getup::kFitted) {
        snprintf(buf, sizeof buf,
                 "\"getup\":{\"on\":%s,\"frames\":%d,\"residual\":%.9g,\"prone_start\":%d},",
                 g_getup_on ? "true" : "false", g_reference.frames,
                 static_cast<double>(g_reference.residual), g_reference.prone_start);
        g_spec += buf;
    }
    if (walkref::kFitted) {
        const float unit[obs::kNumJoints] = {1.0f, 1.0f, 1.0f};      // the residual scales, read off the map
        float zero[walkref::kNumLeg] = {}, r[walkref::kNumLeg];
        walkref::residual(zero, unit, r);
        snprintf(buf, sizeof buf,
                 "\"walkref\":{\"on\":%s,\"residual\":%.9g,\"residual_pitch\":%.9g,\"start_hold_s\":%.9g,"
                 "\"coast_phase\":%.9g},",
                 g_walk_on ? "true" : "false", static_cast<double>(r[0]), static_cast<double>(r[2]),
                 static_cast<double>(walkref::kStartHoldS), static_cast<double>(walkref::kBootStandPhase));
        g_spec += buf;
    }
    // sil_abi 4: the motion limiter's CURRENT config (sil_set_limiter; deg
    // units as the CLI takes them; vmax 0 = off) and its boxcar length.
    snprintf(buf, sizeof buf,
             "\"limiter\":{\"vmax_deg_s\":%.9g,\"amax_deg_s2\":%.9g,"
             "\"jmax_deg_s3\":%.9g,\"on\":%s,\"taps\":%d,\"max_taps\":%d},",
             static_cast<double>(g_limit_deg[0]),
             static_cast<double>(g_limit_deg[1]),
             static_cast<double>(g_limit_deg[2]),
             g_limiter.enabled() ? "true" : "false", g_limiter.taps(),
             obs::kLimitMaxTaps);
    g_spec += buf;
    snprintf(buf, sizeof buf,
             "\"num_joints\":%d,\"act_dim\":%d,\"num_cmd\":%d,"
             "\"hist_len\":%d,\"frame_dim\":%d,\"obs_dim\":%d,"
             "\"control_dt\":%.9g,\"imu_obs\":%s,\"gait_clock\":%s,",
             obs::kNumJoints, obs::kActDim, obs::kNumCmd, obs::kHistLen,
             obs::kFrameDim, obs::kObsDim,
             static_cast<double>(obs::kControlDt),
             obs::kImuObs ? "true" : "false",
             obs::kGaitClock ? "true" : "false");
    g_spec += buf;
    snprintf(buf, sizeof buf,
             "\"frame_offsets\":{\"q\":%d,\"dq\":%d,\"up\":%d,\"linvel\":%d,"
             "\"gyro\":%d,\"prev_action\":%d,\"height\":%d,\"phase\":%d,"
             "\"cmd\":%d},",
             obs::kOffQ, obs::kOffDq, obs::kOffUp, obs::kOffLinVel,
             obs::kOffGyro, obs::kOffPrevAction, obs::kOffHeight,
             obs::kOffPhase, obs::kOffCmd);
    g_spec += buf;

    g_spec += "\"servo_id\":[";
    for (int j = 0; j < obs::kNumJoints; ++j) {
        snprintf(buf, sizeof buf, "%s%d", j ? "," : "",
                 static_cast<int>(obs::kServoId[j]));
        g_spec += buf;
    }
    g_spec += "],\"joint_names\":[";
    for (int j = 0; j < obs::kNumJoints; ++j) {
        snprintf(buf, sizeof buf, "%s\"%s\"", j ? "," : "",
                 obs::kJointNames[j]);
        g_spec += buf;
    }
    // The bus map: every servo the arrays carry, bus order.
    g_spec += "],\"num_bus_joints\":";
    g_spec += std::to_string(obs::kNumBusJoints);
    g_spec += ",\"bus_servo_id\":[";
    for (int b = 0; b < obs::kNumBusJoints; ++b) {
        snprintf(buf, sizeof buf, "%s%d", b ? "," : "",
                 static_cast<int>(obs::kBusServoId[b]));
        g_spec += buf;
    }
    g_spec += "],\"bus_joint_names\":[";
    for (int b = 0; b < obs::kNumBusJoints; ++b) {
        snprintf(buf, sizeof buf, "%s\"%s\"", b ? "," : "",
                 obs::kBusJointNames[b]);
        g_spec += buf;
    }
    // The one thing a harness cannot guess. Spelled out so the python side
    // asserts it instead of assuming an identity (see sil.h).
    g_spec += "],\"sensor_index\":\"bus_index\",";

    snprintf(buf, sizeof buf,
             "\"ready\":%s,\"gait_freq_hz\":%.9g,"
             "\"policy\":{\"source\":\"%s\",\"builtin\":%s,"
             "\"activation\":\"%s\",\"quant\":\"%s\",\"obs_dim\":%d,\"act_dim\":%d,"
             "\"placeholder_weights\":%s,\"layer_sizes\":[",
             g_ready ? "true" : "false", static_cast<double>(g_gait_hz),
             g_net.source().c_str(), g_net.builtin() ? "true" : "false",
             g_net.activation().c_str(), g_net.quant(), g_net.obsDim(), g_net.actDim(),
             (g_net.builtin() && policy::kWeightsArePlaceholder) ? "true"
                                                                 : "false");
    g_spec += buf;
    for (size_t i = 0; i < g_net.layerSizes().size(); ++i) {
        snprintf(buf, sizeof buf, "%s%d", i ? "," : "", g_net.layerSizes()[i]);
        g_spec += buf;
    }
    g_spec += "]}}";
}

}  // namespace

extern "C" {

const char* sil_last_error(void) { return g_error.c_str(); }

const char* sil_spec(void) {
    buildSpec();
    return g_spec.c_str();
}

int sil_init(const char* weights_path, const char* cal_path,
             float gait_freq_hz) {
    g_ready = false;
    g_error.clear();

    std::string err;
    if (!sil::loadCalibration(cal_path, g_cal, err)) {
        setError("calibration: " + err);
        return -1;
    }
    if (!g_net.load(weights_path, err)) {
        setError("weights: " + err);
        return -2;
    }
    if (g_net.obsDim() != obs::kObsDim) {
        char msg[160];
        snprintf(msg, sizeof msg,
                 "weights: obs_dim %d but this build assembles %d "
                 "(obs_spec.h drift -- regenerate one side)",
                 g_net.obsDim(), obs::kObsDim);
        setError(msg);
        return -3;
    }
    if (g_net.actDim() != obs::kActDim) {
        char msg[128];
        snprintf(msg, sizeof msg, "weights: act_dim %d but the plant has %d",
                 g_net.actDim(), obs::kActDim);
        setError(msg);
        return -3;
    }

    g_gait_hz = (gait_freq_hz > 0.0f) ? gait_freq_hz : obs::kGaitFreqHz;
    g_clock.setFrequency(g_gait_hz);
    // init == boot: shaping back to the firmware default (see sil.h).
    // A build around the walking reference boots as it was trained (walkref/deployed.h kBoot*).
    sil_set_shaper(g_walk_on ? walkref::kBootShaperHz : obs::kShaperPoleHz);
    sil_set_limiter(0.0f, obs::kLimitAmaxDeg, obs::kLimitJmaxDeg);   // boot: off
    if (g_walk_on) {
        sil_set_stand_clock(static_cast<int>(walkref::kBootStandClock), walkref::kBootStandPhase);
    } else {
        sil_set_stand_clock(0, 3.14159265f);  // boot: as trained (ctrl_task g_stand_clock)
    }
    g_walk.setStartHold(walkref::kStartHoldS);
    g_heading_on = false;
    g_ramp_on = false;
    g_reference = getup::kReference;
    g_ready = true;
    sil_reset();
    return 0;
}

void sil_set_stand_clock(int mode, float stand_phase) {
    g_stand_clock = mode == 1   ? obs::StandClock::kFreeze
                    : mode == 2 ? obs::StandClock::kCoast
                                : obs::StandClock::kRun;
    g_stand_phase = stand_phase;
}

void sil_set_shaper(float pole_hz) {
    g_shape_hz = pole_hz > 0.0f ? pole_hz : 0.0f;
    if (g_shape_hz > 0.0f) {
        g_shaper.setPole(g_shape_hz, obs::kControlDt);
    } else {
        g_shaper.invalidate();
    }
}

void sil_set_limiter(float vmax_deg_s, float amax_deg_s2, float jmax_deg_s3) {
    // ctrl_task's rule: configured in deg units -> rad exactly as there; off
    // (vmax or amax <= 0) forgets the seed, so turning it on again reseeds
    // from the next tick's sensed positions.
    g_limit_deg[0] = vmax_deg_s > 0.0f ? vmax_deg_s : 0.0f;
    g_limit_deg[1] = amax_deg_s2 > 0.0f ? amax_deg_s2 : 0.0f;
    g_limit_deg[2] = jmax_deg_s3 > 0.0f ? jmax_deg_s3 : 0.0f;
    g_limiter.configure(g_limit_deg[0] * obs::kDegToRad,
                        g_limit_deg[1] * obs::kDegToRad,
                        g_limit_deg[2] * obs::kDegToRad, obs::kControlDt);
    if (!g_limiter.enabled()) g_limiter.invalidate();
}

int sil_limit_trace(float vmax_deg_s, float amax_deg_s2, float jmax_deg_s3,
                    int n, const float* q0, const float* targets,
                    float* out_pos, float* out_vel) {
    if (n < 0 || !q0 || (n > 0 && (!targets || !out_pos || !out_vel))) {
        setError("sil_limit_trace: bad arguments");
        return -1;
    }
    obs::MotionLimiter lim;
    lim.configure(vmax_deg_s * obs::kDegToRad, amax_deg_s2 * obs::kDegToRad,
                  jmax_deg_s3 * obs::kDegToRad, obs::kControlDt);
    lim.reset(q0);
    for (int t = 0; t < n; ++t) {
        const size_t o = static_cast<size_t>(t) * obs::kNumJoints;
        lim.update(targets + o, out_pos + o, out_vel + o);
    }
    return lim.taps();
}

// The stance trim on the gait clock (ctrl_task `trim policy on`): on/off, gains, learned T (rad, hike).
// Takes effect now and resets the trim (like an arm). 0 = ok.
int sil_set_trim(int on, float kp, float ki, float t_l, float t_r) {
    balance::TrimConfig tc;
    tc.kp = kp;
    tc.ki = ki;
    if (balance::validateTrim(tc) != nullptr) {
        setError("sil_set_trim: gains refused");
        return -1;
    }
    g_trim.configure(tc);
    g_trim.stop();
    g_trim.setLearned('L', t_l);
    g_trim.setLearned('R', t_r);
    g_trim_drv.reset();
    g_trim_il = g_trim_ir = -1;
    for (int i = 0; i < obs::kNumJoints; ++i) {
        if (!strcmp(obs::kJointNames[i], "L_hip_roll")) g_trim_il = i;
        if (!strcmp(obs::kJointNames[i], "R_hip_roll")) g_trim_ir = i;
    }
    g_trim_on = on != 0;
    return 0;
}

// out[4]: hike (rad), T_L, T_R, state
void sil_trim_state(float* out4) {
    out4[0] = g_trim.hike();
    out4[1] = g_trim.learned('L');
    out4[2] = g_trim.learned('R');
    out4[3] = static_cast<float>(g_trim.state());
}

void sil_reset(void) {
    // ctrl_task's "we just took the bus" path: a fresh ring, a zeroed
    // prev_action and an unprimed history, so the next tick's own frame
    // fills every history slot (walker_env does the same on env.reset()).
    g_hist = obs::History();
    memset(g_prev_action, 0, sizeof g_prev_action);
    memset(g_frame, 0, sizeof g_frame);
    memset(g_obs, 0, sizeof g_obs);
    memset(g_action, 0, sizeof g_action);
    g_clock.setPhase(0.0f);
    g_primed = false;
    // ctrl_task reseeds the shaper from measured q on a torque (re)engage;
    // here that is the next tick's sensed positions.
    g_shaper.invalidate();
    g_limiter.invalidate();
    g_trim.stop();                 // the learned T stays (sil_set_trim sets it per episode)
    g_trim_drv.reset();
    g_getup.stop();
    g_fall.clear();
    g_flail.reset();
    g_getup_state = SIL_GETUP_IDLE;
    g_att_set = false;
    g_imu_age_ms = 0;
    g_ramp_ticks = 0;
    walkReset();
}

void sil_set_imu_age(uint32_t ms) { g_imu_age_ms = ms; }

void sil_set_imu_frozen(uint32_t ms) {
    // the sampler's reads since the last new numbers (every 4 ms), through the driver's check
    imu::FrozenCheck fc;
    const float same[3] = {0.0f, 0.0f, 9.81f};
    uint32_t last_ok = 0;
    for (uint32_t t = 0; t <= ms; t += 4) {
        if (!fc.update(same, same, 1000ull * t)) last_ok = t;
    }
    g_imu_age_ms = ms - last_ok;
}

int sil_set_attitude(const float* quat) {
    if (!quat) {
        setError("sil_set_attitude called with a null argument");
        return -1;
    }
    memcpy(g_att, quat, sizeof g_att);
    g_att_set = true;
    return 0;
}

void sil_set_getup(int on) {
    g_getup_on = getup::kFitted && on != 0;
    sil_reset();
}

int sil_set_getup_residual(float rad) {
    if (!getup::kFitted || !(rad > 0.0f && rad < 1.0f)) {
        setError("sil_set_getup_residual: no reference in this build, or not within 0 to 1 rad");
        return -1;
    }
    g_reference.residual = rad;
    sil_reset();
    return 0;
}

void sil_set_ramp(int on) { g_ramp_on = on != 0; }

void sil_getup_state(float* out4) {
    out4[0] = static_cast<float>(g_getup_state);
    out4[1] = g_getup.offDeg();
    out4[2] = static_cast<float>(g_getup.frame());
    out4[3] = static_cast<float>(g_flail.trip());
}

void sil_set_walkref(int on) {
    g_walk_on = walkref::kFitted && on != 0;
    sil_reset();
}

void sil_set_start_hold(float seconds) { g_walk.setStartHold(seconds); }

void sil_set_heading(int on) { g_heading_on = on != 0; }

void sil_walkref_state(float* out20) {
    const walkref::Output& o = g_walk.output();
    out20[0] = static_cast<float>(g_walk_state);
    out20[1] = static_cast<float>(g_flail.tripped() ? g_flail.trip() : g_flail_grace.trip());
    out20[2] = static_cast<float>(g_walk_recovers);
    out20[3] = static_cast<float>(o.flags);
    out20[4] = o.h;
    out20[5] = o.rock_hat;
    out20[6] = g_walk.holding() ? 1.0f : 0.0f;
    out20[7] = g_flail.peakPoseDeg();
    memcpy(out20 + 8, o.q, sizeof o.q);
}

int sil_tick(const SilSensors* in, SilTargets* out) {
    if (!g_ready) {
        setError("sil_tick before a successful sil_init");
        return -1;
    }
    if (!in || !out) {
        setError("sil_tick called with a null argument");
        return -2;
    }
    const bool getting_up = g_getup_on;
    if (getting_up) {
        if (!g_att_set) {
            setError("this build's policy corrects a recorded get-up: sil_set_attitude before every tick");
            return -3;
        }
        g_att_set = false;
        if (!getupTick(in)) {
            limpTargets(in, out);
            return 0;
        }
    }
    const bool walking = g_walk_on;
    if (walking) {
        if (g_heading_on && !g_att_set) {
            setError("the heading hold needs sil_set_attitude before every tick");
            return -3;
        }
        g_att_set = false;
        g_walk_ms += kTickMs;
        if (g_walk_state == SIL_WALKREF_RUNNING && imu::lost(true, g_imu_age_ms)) {     // first, as in ctrl_task
            g_walk_state = SIL_WALKREF_IMU_LOST;
        }
        if (g_walk_state == SIL_WALKREF_RUNNING &&
            g_fall.update(fallguard::Motion::kPolicy, true, in->up, in->gyro, g_walk_ms) == fallguard::Event::kFell) {
            g_walk_state = SIL_WALKREF_FELL;
        }
        if (g_walk_state != SIL_WALKREF_RUNNING) {
            limpTargets(in, out);
            if (g_walk_state == SIL_WALKREF_FLAIL) memcpy(out->goal_ticks, g_frozen, sizeof g_frozen);
            return 0;
        }
    }

    // -- sense:the bus's view -> the sim's joint order ---------------------
    // Byte-for-byte what readJoints() does, minus the transport: the servo's
    // sign-magnitude words go through scsbus::signMag (NOT two's complement --
    // that is the vendor-UI byte-order bug this harness exists to catch), then
    // through the per-joint calibration.
    float q[obs::kNumJoints];
    float dq[obs::kNumJoints];
    for (int j = 0; j < obs::kNumJoints; ++j) {
        const int slot = slotOf(j);
        const int32_t pos = scsbus::signMag(in->pos_ticks[slot], 15);
        const int32_t vel =
            scsbus::signMag(static_cast<uint16_t>(in->vel_ticks[slot]), 15);
        q[j] = obs::stepsToAngle(j, pos, g_cal);
        dq[j] = obs::stepsPerSecToRadPerSec(j, vel, g_cal);
    }

    // -- observe ------------------------------------------------------------
    // Same plain-stand gate as ctrl_task.cpp: a freeze-trained policy must
    // see the frozen clock HERE too, or the SIL column grades it against a
    // stand obs training never produced (found 2026-08-30: v22fix_e_s128
    // scored 39/144 SIL vs 69/144 py with the clock always running).
    // cmd layout (walker_env.set_command): [0]=vx, [1]=vy, [2]=wz,
    // [4]=lift. Training's plain_stand gate (env_mjx): no locomotion
    // command AND no lift -- marches/balances keep their clock. Must stay
    // bit-identical to ctrl_task.cpp's gate.
    // Frozen command channels pinned to their trained value, as ctrl_task.cpp
    // does (policy/mlp.h pinFrozen), before the clock gate reads them -- from
    // the LOADED net's normaliser, so a .silw of another run pins its own.
    float cmd[obs::kNumCmd];
    memcpy(cmd, in->cmd, sizeof cmd);
    if (getting_up) {      // the link's command is not used: the stand, as trained
        for (int i = 0; i < obs::kNumCmd; ++i) cmd[i] = i == 3 ? 1.0f : 0.0f;
    }
    policy::pinFrozenNet(g_net.net(), obs::kOffCmd, obs::kNumCmd, cmd);
    if (walking) walkCommand(cmd);
    const float phase_was = g_clock.phase();
    // THE clock rule, shared with ctrl_task.cpp (obs::tickGaitClock): speed
    // clock under a command; at a plain stand a freeze-trained run holds and
    // any other follows the stand-clock option (sil_set_stand_clock).
    obs::tickGaitClock(g_clock, cmd, g_stand_clock, g_stand_phase);

    obs::Inputs inp{};
    memcpy(inp.q, q, sizeof q);
    memcpy(inp.dq, dq, sizeof dq);
    memcpy(inp.up, in->up, sizeof inp.up);
    memcpy(inp.gyro, in->gyro, sizeof inp.gyro);
    memcpy(inp.prev_action, g_prev_action, sizeof g_prev_action);
    inp.phase = walking ? phase_was : g_clock.phase();     // ctrl_task: the trained env's clock order
    memcpy(inp.cmd, cmd, sizeof cmd);
    if (getting_up) {
        g_getup.up(g_att, inp.up);
        inp.cmd[getup::kPhaseCmd] = g_getup.phase();
    }

    obs::assembleFrame(inp, g_frame);
    if (!g_primed) {
        g_hist.fill(g_frame);
        g_primed = true;
        // Hold every slot the policy does not drive: at the deployed run's
        // trained target when it holds that servo (obs_spec.h kHeld*),
        // otherwise where it is now. (No takeover ramp: sil_reset is an
        // episode start, not a bench->run handover.)
        for (int b = 0; b < obs::kNumBusJoints; ++b) {
            const int h = obs::heldIndexOfBus(b);
            g_hold[b] = static_cast<uint16_t>(
                h >= 0 ? obs::busAngleToStepsRaw(b, obs::kHeldTarget[h], g_cal)
                       : scsbus::signMag(in->pos_ticks[b], 15));
        }
    }
    g_hist.build(g_frame, g_obs);

    // -- act ----------------------------------------------------------------
    g_net.forward(g_obs, g_action);    // float, or the int8 net (sil_net.h)
    g_hist.push(g_frame);            // after the policy has been fed
    memcpy(g_prev_action, g_action, sizeof g_prev_action);

    float angle[obs::kNumJoints];
    if (walking) {
        walkReference(in, inp);
        g_walk.target(g_action, angle);
    } else if (getting_up) {
        g_getup.target(g_action, angle);
    } else {
        obs::actionToAngles(g_action, angle);
    }
    float raw_angle[obs::kNumJoints];
    memcpy(raw_angle, angle, sizeof raw_angle);

    // -- shape: the mirror of ctrl_task's act path --------------------------
    if (g_shape_hz > 0.0f) {
        if (!g_shaper.primed()) g_shaper.reset(q);   // sensed == measured
        g_shaper.update(angle, angle);
    }
    // -- takeover ramp (sil_set_ramp): the mirror of ctrl_task's --
    if (g_ramp_on && g_ramp_ticks < kRampTicks) {
        if (g_ramp_ticks == 0) memcpy(g_ramp_hold, q, sizeof g_ramp_hold);
        ++g_ramp_ticks;
        const float r = static_cast<float>(g_ramp_ticks) / static_cast<float>(kRampTicks);
        for (int j = 0; j < obs::kNumJoints; ++j) angle[j] = g_ramp_hold[j] + r * (angle[j] - g_ramp_hold[j]);
    }
    // -- stance trim on the clock: the mirror of ctrl_task's --
    if (g_trim_on && g_trim_il >= 0 && g_trim_ir >= 0) {
        const gaitplay::Support sup = gaitplay::supportFromPhase(inp.phase, gaitplay::clockWalking(cmd, obs::kNumCmd, obs::kStandBand));
        balance::SupportIn sin_;
        sin_.stance = sup.stance;
        sin_.progress = sup.progress;
        sin_.lowering = sup.lowering;
        float roll = NAN;
        balance::rollFromUp(in->up, &roll);
        balance::StepReport rep;
        g_trim_drv.step(sin_, roll, obs::kControlDt, &rep);
        if (g_trim.engaged()) angle[g_trim.side() == 'L' ? g_trim_il : g_trim_ir] += g_trim.hipJoint();
        if (g_trim_drv.residualSide() != 0) {
            angle[g_trim_drv.residualSide() == 'L' ? g_trim_il : g_trim_ir] += g_trim_drv.residualHip();
        }
    }
    // -- limit: the mirror of ctrl_task's (seeded at the sensed q, at rest) --
    float lim_vel[obs::kNumJoints] = {};
    const bool limiting = g_limiter.enabled();
    if (limiting) {
        if (!g_limiter.primed()) g_limiter.reset(q);
        g_limiter.update(angle, angle, lim_vel);
    }
    const bool speeds = g_shape_hz > 0.0f || limiting;

    if (getting_up) {
        // -- flail guard: ctrl_task judges a get-up only once it is up and the reference is over --
        if (g_getup.stood() && g_getup.ended()) {
            float limit[obs::kNumJoints];
            for (int j = 0; j < obs::kNumJoints; ++j) {
                limit[j] = flailguard::poseLimitDeg(obs::kJointNames[j]) * obs::kDegToRad;
            }
            flailguard::Input fin;
            fin.n = obs::kNumJoints;
            fin.target = angle;
            fin.raw = raw_angle;
            fin.stand = getup::kStand;
            fin.pose_limit = limit;
            fin.stand_cmd = true;
            fin.pose_armed = true;
            fin.imu_valid = true;
            fin.up = inp.up;
            fin.gyro = inp.gyro;
            if (g_flail.update(fin, kTickMs) != flailguard::Trip::kNone) {
                g_getup_state = SIL_GETUP_FLAIL;
                limpTargets(in, out);
                return 0;
            }
        }
        g_getup.advance();
    }
    if (walking && walkFlail(inp, angle, raw_angle, g_clock.phase() != phase_was)) {
        limpTargets(in, out);              // ctrl_task writeHoldHere: stay where you are, torque on
        memcpy(g_frozen, out->goal_ticks, sizeof g_frozen);
        return 0;
    }

    for (int b = 0; b < obs::kNumBusJoints; ++b) {
        if (obs::busToPolicy(b) >= 0) continue;
        out->goal_ticks[b] = g_hold[b];
        out->goal_speed[b] =
            speeds
                ? obs::goalSpeedSteps(g_hold[b],
                                      scsbus::signMag(in->pos_ticks[b], 15))
                : 0;
    }
    float written[obs::kNumJoints];
    for (int j = 0; j < obs::kNumJoints; ++j) {
        const int32_t steps = obs::angleToSteps(j, angle[j], g_cal);
        g_goal_steps[j] = steps;
        written[j] = obs::stepsToAngle(j, steps, g_cal);
        // angleToSteps already clamps to the encoder's 0..4095; the cast is
        // the SYNC WRITE's 16-bit field.
        out->goal_ticks[slotOf(j)] = static_cast<uint16_t>(steps);
        // The goal speed rides on the same measured position ctrl_task uses
        // (g_fb[i].position there, the sensed ticks here).
        out->goal_speed[slotOf(j)] =
            limiting ? obs::limitGoalSpeedSteps(lim_vel[j])
            : g_shape_hz > 0.0f
                ? obs::goalSpeedSteps(
                      steps, scsbus::signMag(in->pos_ticks[slotOf(j)], 15))
                : 0;
    }
    if (walking) g_walk.wrote(written);
    memcpy(out->action, g_action, sizeof g_action);
    memcpy(out->obs, g_obs, sizeof g_obs);
    return 0;
}

}  // extern "C"
