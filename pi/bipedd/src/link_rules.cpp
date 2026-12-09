#include "link_rules.hpp"

#include <algorithm>
#include <climits>
#include <cmath>
#include <cstdio>
#include <cstring>

#include "linkproto/framing.h"

namespace bipedd {

using linkproto::kFlagArm;
using linkproto::kFlagEnable;
using linkproto::kFlagEstop;
using linkproto::kFlagHome;
using linkproto::kFlagStop;

// The order is robo/robot.json's (tools/gen_robot_json.py writes the same order).
const Channel kChannels[kNumChannels] = {
    {"vx", -linkproto::kVBackMax, linkproto::kVFwdMax, 0.0f, false},
    {"vy", -linkproto::kVyMax, linkproto::kVyMax, 0.0f, false},
    {"wz", -linkproto::kWMax, linkproto::kWMax, 0.0f, false},
    {"crouch", linkproto::kCrouchMin, 1.0f, 1.0f, true},
    {"lift", -1.0f, 1.0f, 0.0f, false},
    {"foot_dx", -linkproto::kFootDMax, linkproto::kFootDMax, 0.0f, false},
    {"foot_dz", -linkproto::kFootDMax, linkproto::kFootDMax, 0.0f, false},
    {"arm", 0.0f, 1.0f, 0.0f, true},
};

const Channel* findChannel(const std::string& name) {
    for (const Channel& c : kChannels) {
        if (name == c.name) return &c;
    }
    return nullptr;
}

namespace {

float clampTo(const Channel& c, float v) {
    if (v < c.min) return c.min;
    if (v > c.max) return c.max;
    return v;
}

}  // namespace

IntentState::Resolved IntentState::resolve(const std::map<std::string, float>& channels) {
    Resolved r;
    r.sp.crouch = crouch_;
    for (const auto& [name, value] : channels) {
        const Channel* c = findChannel(name);
        if (c == nullptr) {
            ++r.unknown;
            continue;
        }
        if (!std::isfinite(value)) continue;   // absent: a motion channel 0, a held one kept
        const float v = clampTo(*c, value);
        if (name == "vx") {
            r.sp.vx = v;
        } else if (name == "vy") {
            r.sp.vy = v;
        } else if (name == "wz") {
            r.sp.wz = v;
        } else if (name == "crouch") {
            r.sp.crouch = v;
        } else if (name == "lift") {
            r.sp.lift = v;
        } else if (name == "foot_dx") {
            r.sp.foot_dx = v;
        } else if (name == "foot_dz") {
            r.sp.foot_dz = v;
        } else {   // "arm": 0 or 1, the nearer
            r.has_arm = true;
            r.arm = v >= 0.5f;
        }
    }
    crouch_ = r.sp.crouch;
    return r;
}

ArmEdge IntentState::armEdge(const Resolved& r) {
    if (!r.has_arm) return ArmEdge::None;
    const int now = r.arm ? 1 : 0;
    const int was = arm_;
    arm_ = now;
    if (was < 0) return ArmEdge::Recorded;
    if (was == now) return ArmEdge::None;
    return now != 0 ? ArmEdge::Rise : ArmEdge::Fall;
}

void IntentState::resetHeld() {
    crouch_ = 1.0f;
    arm_ = -1;
}

int milli(float x) {
    const double v = std::nearbyint(static_cast<double>(x) * 1000.0);
    if (v > 32767.0) return 32767;
    if (v < -32768.0) return -32768;
    return static_cast<int>(v);
}

bool extrasAtDefaults(const Frame& f) {
    return milli(f.vy) == 0 && milli(f.crouch) == 1000 && milli(f.lift) == 0 &&
           milli(f.foot_dx) == 0 && milli(f.foot_dz) == 0;
}

bool commands(const Setpoint& sp) {
    return milli(sp.vx) != 0 || milli(sp.vy) != 0 || milli(sp.wz) != 0 ||
           milli(sp.crouch) != 1000 || milli(sp.lift) != 0 || milli(sp.foot_dx) != 0 ||
           milli(sp.foot_dz) != 0;
}

Frame intentFrame(bool armed, bool estop, const Setpoint& sp) {
    Frame f;
    f.flags = kRequestBits;
    if (armed) f.flags = static_cast<uint8_t>(f.flags | kFlagArm);
    if (estop) {
        f.flags = static_cast<uint8_t>(f.flags | kFlagEstop);
        return f;
    }
    if (!armed || !commands(sp)) return f;
    f.flags = static_cast<uint8_t>(f.flags | kFlagEnable);
    f.vx = sp.vx;
    f.vy = sp.vy;
    f.wz = sp.wz;
    f.crouch = sp.crouch;
    f.lift = sp.lift;
    f.foot_dx = sp.foot_dx;
    f.foot_dz = sp.foot_dz;
    return f;
}

Frame standFrame(bool armed, bool estop, bool home) {
    Frame f;
    f.flags = kRequestBits;
    if (armed) f.flags = static_cast<uint8_t>(f.flags | kFlagArm);
    if (estop) f.flags = static_cast<uint8_t>(f.flags | kFlagEstop);
    if (home) f.flags = static_cast<uint8_t>(f.flags | kFlagHome);
    return f;
}

Frame stopFrame() {
    Frame f;
    f.flags = static_cast<uint8_t>(kFlagStop | kFlagEstop | kRequestBits);
    return f;
}

size_t encodeFrame(uint8_t* out, uint32_t seq, const Frame& f) {
    if (extrasAtDefaults(f)) return linkproto::encodeCommand(out, seq, f.vx, f.wz, f.flags);
    linkproto::Command cmd;
    cmd.seq = seq;
    cmd.vx = f.vx;
    cmd.wz = f.wz;
    cmd.flags = f.flags;
    cmd.vy = f.vy;
    cmd.crouch = f.crouch;
    cmd.lift = f.lift;
    cmd.foot_dx = f.foot_dx;
    cmd.foot_dz = f.foot_dz;
    return linkproto::encodeCommandExt(out, cmd);
}

size_t encodeFrameNext(uint8_t* out, uint32_t& seq, const Frame& f) {
    for (;;) {
        const size_t n = encodeFrame(out, seq++, f);
        if (n != linkproto::kCmdLenExt || !linkproto::extFrameSplits(out)) return n;
    }
}

Adopted adopt(bool fresh, LinkState state) {
    Adopted a;
    a.armed = fresh && state != LinkState::kBench;
    a.estop = fresh && state == LinkState::kEstop;
    return a;
}

bool armLost(bool armed, int64_t armed_since_ms, bool fresh, LinkState state, int64_t now_ms) {
    return armed && fresh && state == LinkState::kBench && now_ms - armed_since_ms > kArmSyncMs;
}

bool registrationDue(bool have_board, bool level_low, bool busy, int64_t start_ms,
                     int64_t last_beacon_ms, int64_t last_frame_ms, int64_t now_ms) {
    if (!have_board || !level_low || busy) return false;
    const int64_t silent_since = last_beacon_ms >= 0 ? last_beacon_ms : start_ms;
    if (now_ms - silent_since < kRegisterMs) return false;
    return last_frame_ms < 0 || now_ms - last_frame_ms >= kRegisterMs;
}

bool armSilent(bool armed, int64_t start_ms, int64_t last_beacon_ms, int64_t last_frame_ms,
               int64_t now_ms, int64_t silent_ms) {
    if (!armed) return false;
    const int64_t heard = std::max(last_beacon_ms >= 0 ? last_beacon_ms : start_ms, last_frame_ms);
    return now_ms - heard >= silent_ms;
}

const char* stateName(LinkState s) {
    switch (s) {
        case LinkState::kLive: return "LIVE";
        case LinkState::kStand: return "STAND";
        case LinkState::kRelax: return "RELAX";
        case LinkState::kEstop: return "ESTOP";
        case LinkState::kLowBattLand: return "VLAND";
        case LinkState::kLowBattSafe: return "VSAFE";
        case LinkState::kFallen: return "FALLEN";
        case LinkState::kBench: return "BENCH";
    }
    return "UNKNOWN";
}

const char* armResultName(ArmResult r) {
    switch (r) {
        case ArmResult::kNone: return "NONE";
        case ArmResult::kAccepted: return "ACCEPTED";
        case ArmResult::kRefusedNoCal: return "REFUSED_NO_CAL";
        case ArmResult::kDisarmedFall: return "DISARMED_FALL";
        case ArmResult::kDisarmedHome: return "DISARMED_HOME";
        case ArmResult::kHomeNoCal: return "HOME_NO_CAL";
        case ArmResult::kHomeLowBatt: return "HOME_LOW_BATT";
        case ArmResult::kHomeBusFailed: return "HOME_BUS_FAILED";
        case ArmResult::kHomePending: return "HOME_PENDING";
        case ArmResult::kHomeNotReached: return "HOME_NOT_REACHED";
        case ArmResult::kRefusedGains: return "REFUSED_GAINS";
        case ArmResult::kRefusedPolicy: return "REFUSED_POLICY";
        case ArmResult::kDisarmedFlail: return "DISARMED_FLAIL";
        case ArmResult::kDisarmedStop: return "DISARMED_STOP";
        case ArmResult::kRailDown: return "RAIL_DOWN";
    }
    return "UNKNOWN";
}

const char* battEventCode(uint8_t level) {
    switch (level) {
        case 0: return nullptr;
        case 1: return "BATT_WARN";
        case 2: return "BATT_LAND";
        default: return "BATT_SAFE";
    }
}

const char* battLevelName(uint8_t level) {
    switch (level) {
        case 0: return "OK";
        case 1: return "WARN";
        case 2: return "LANDING";
        case 3: return "SAFE";
        default: return "UNKNOWN";
    }
}

bool HaltWatch::onBeacon(int64_t now_ms, bool have_pwr, uint8_t batt, int64_t hold_ms) {
    const bool gap = last_ms_ >= 0 && now_ms - last_ms_ >= kFreshMs;
    last_ms_ = now_ms;
    if (raised_) return false;
    if (!have_pwr || batt < kHaltLevel) {
        holding_ = false;
        return false;
    }
    if (!holding_ || gap) {
        holding_ = true;
        since_ms_ = now_ms;
    }
    if (now_ms - since_ms_ < hold_ms) return false;
    raised_ = true;
    return true;
}

std::string haltLine(uint8_t level, uint16_t pack_mv, int64_t held_ms, const std::string& utc) {
    char pack[32];
    if (pack_mv != 0) {
        std::snprintf(pack, sizeof pack, "pack %u.%03u V", pack_mv / 1000u, pack_mv % 1000u);
    } else {
        std::snprintf(pack, sizeof pack, "pack not read");
    }
    return std::string("battery guard ") + battLevelName(level) + " (level " + std::to_string(level) +
           ") for " + std::to_string(held_ms) + " ms, " + pack + ", " + utc;
}

std::vector<std::string> powerFlagNames(uint8_t pwr_flags) {
    static const char* const kNames[] = {"PWR_LITE",          "PWR_SERVO_EN",   "PWR_ESTOP",
                                         "PWR_ESTOP_LATCHED", "PWR_RAIL_VALID", "PWR_GUARD_PACK"};
    std::vector<std::string> out;
    for (unsigned b = 0; b < 8; ++b) {
        if (((static_cast<unsigned>(pwr_flags) >> b) & 1u) == 0) continue;
        out.emplace_back(b < 6 ? kNames[b] : "PWR_BIT" + std::to_string(b));
    }
    return out;
}

std::vector<std::string> diagFlagNames(uint8_t diag) {
    std::vector<std::string> out;
    if ((diag & linkproto::kDiagRun) != 0) out.emplace_back("RUN");
    out.emplace_back((diag & linkproto::kDiagCalOk) != 0 ? "CAL_OK" : "NO_CAL");
    out.emplace_back(armResultName(linkproto::diagArmResult(diag)));
    return out;
}

const char* const kJointNames[linkproto::kNumJoints] = {
    "R_hip_roll", "R_hip_pitch", "R_knee",       "R_ankle",      "L_hip_roll", "L_hip_pitch",
    "L_knee",     "L_ankle",     "R_hip_yaw",    "L_hip_yaw",    "R_ankle_roll", "L_ankle_roll",
    "neck_yaw",   "R_shoulder",  "R_elbow",      "L_shoulder",   "L_elbow",
};

std::string faultNames(uint32_t servo_err) {
    std::string out;
    for (unsigned b = 0; b < 32; ++b) {
        if ((servo_err >> b & 1u) == 0) continue;
        if (!out.empty()) out += ' ';
        out += b < linkproto::kNumJoints ? std::string(kJointNames[b]) : "bit" + std::to_string(b);
    }
    return out;
}

// -- Sequencer ------------------------------------------------------------------------------------

void Sequencer::startStop(int64_t now_ms) {
    kind_ = Kind::Stop;
    left_ = kStopFrames;
    period_ms_ = kStopFrameMs;
    next_ms_ = now_ms;
}

void Sequencer::startHome(int64_t now_ms) {
    kind_ = Kind::Home;
    left_ = kHomeFrames + 1;   // the last one lets the level fall
    period_ms_ = kHomeFrameMs;
    next_ms_ = now_ms;
}

Sequencer::Kind Sequencer::due(int64_t now_ms) {
    if (left_ <= 0 || now_ms < next_ms_) return Kind::None;
    const Kind k = kind_ == Kind::Home && left_ == 1 ? Kind::HomeFall : kind_;
    --left_;
    // From the actual send time, never the schedule: a late frame is followed by a full period,
    // not a catch-up (link_rules.hpp, Sequencer, says why).
    next_ms_ = now_ms + period_ms_;
    return k;
}

int64_t Sequencer::deadline() const { return left_ > 0 ? next_ms_ : INT64_MAX; }

// -- HomeWatch ------------------------------------------------------------------------------------

void HomeWatch::start(int64_t now_ms, bool have_verdict, ArmResult verdict) {
    active_ = true;
    start_ms_ = now_ms;
    had_verdict_ = have_verdict;
    at_start_ = verdict;
    moving_ = false;
    saw_verdict_ = false;
    said_no_answer_ = false;
    last_ = ArmResult::kNone;
}

HomeWatch::Outcome HomeWatch::onBeacon(int64_t now_ms, LinkState state, uint8_t diag) {
    if (!active_ || state != LinkState::kBench) return Outcome::None;
    const ArmResult r = linkproto::diagArmResult(diag);
    if (!linkproto::isHomeResult(r)) return Outcome::None;
    saw_verdict_ = true;
    last_ = r;
    if (r == ArmResult::kHomePending) {
        moving_ = true;
        return Outcome::None;
    }
    const bool fresh =
        !had_verdict_ || r != at_start_ || moving_ || now_ms - start_ms_ >= kHomeAnswerMs;
    if (!fresh) return Outcome::None;
    active_ = false;
    return r == ArmResult::kDisarmedHome ? Outcome::Homed : Outcome::Failed;
}

HomeWatch::Outcome HomeWatch::onTick(int64_t now_ms, int64_t timeout_ms) {
    if (!active_ || now_ms - start_ms_ < timeout_ms) return Outcome::None;
    active_ = false;
    return Outcome::TimedOut;
}

bool HomeWatch::noAnswer(int64_t now_ms) {
    if (!active_ || said_no_answer_ || saw_verdict_ || now_ms - start_ms_ < kHomeAnswerMs) {
        return false;
    }
    said_no_answer_ = true;
    return true;
}

// -- BeaconTracker --------------------------------------------------------------------------------

bool BeaconTracker::onBeacon(const Telemetry& t, std::vector<LinkEvent>& out) {
    const bool bench = t.state == LinkState::kBench;
    const uint8_t diag = linkproto::telemetryDiag(t);
    const ArmResult verdict = linkproto::diagArmResult(diag);
    // The verdict NONE exists only between a boot and the first mode request: seen again after
    // anything else, the board restarted.
    const bool restarted = seen_running_ && bench && verdict == ArmResult::kNone;
    if (restarted) {
        out.push_back({true, "BOARD_RESTART",
                       "the board reports BENCH with no mode request since boot: it restarted"});
        seen_running_ = false;
    }
    if (!bench || verdict != ArmResult::kNone) seen_running_ = true;

    if (have_ && t.state != state_) {
        out.push_back({t.state == LinkState::kFallen || t.state == LinkState::kEstop ||
                           t.state == LinkState::kLowBattLand || t.state == LinkState::kLowBattSafe,
                       "LINK_STATE", std::string(stateName(state_)) + " -> " + stateName(t.state)});
    }
    // The verdict and the calibration bit, while BENCH (nothing else carries the byte).
    const uint8_t mask = static_cast<uint8_t>(linkproto::kDiagArmMask | linkproto::kDiagCalOk);
    if (bench && (!have_diag_ || (diag & mask) != (diag_ & mask))) {
        const bool refusal = verdict == ArmResult::kRefusedNoCal ||
                             verdict == ArmResult::kRefusedGains ||
                             verdict == ArmResult::kRefusedPolicy ||
                             verdict == ArmResult::kHomeNoCal ||
                             verdict == ArmResult::kHomeLowBatt ||
                             verdict == ArmResult::kHomeBusFailed ||
                             verdict == ArmResult::kHomeNotReached ||
                             verdict == ArmResult::kRailDown ||
                             verdict == ArmResult::kDisarmedFall ||
                             verdict == ArmResult::kDisarmedFlail;
        out.push_back({refusal, "BENCH_REASON",
                       std::string(armResultName(verdict)) + ": " + linkproto::diagReason(diag)});
        have_diag_ = true;
        diag_ = diag;
    }
    if (t.have_pwr != 0) {
        if (t.batt > batt_) {
            const char* code = battEventCode(t.batt);
            if (code != nullptr) {
                out.push_back({true, code,
                               std::string("battery guard ") + battLevelName(t.batt) + ", pack " +
                                   (t.pack_mv != 0 ? std::to_string(t.pack_mv) + " mV"
                                                   : std::string("not read"))});
            }
        }
        batt_ = t.batt;
    }
    if ((!have_ && t.servo_err != 0) || (have_ && t.servo_err != servo_err_)) {
        out.push_back({t.servo_err != 0, "SERVO_ERR",
                       t.servo_err != 0 ? "faulted: " + faultNames(t.servo_err)
                                        : std::string("no servo faulted")});
    }
    servo_err_ = t.servo_err;
    state_ = t.state;
    have_ = true;
    return restarted;
}

}  // namespace bipedd
