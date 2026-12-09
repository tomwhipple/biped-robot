// bipedd's pure half: what goes on the wire for each thing that happens on the bus, and what the
// beacons mean. No sockets, no clock (time is a monotonic millisecond count passed in), no bus:
// tests/test_units.cpp drives all of it.
//
// Every byte comes from the firmware's own codec (firmware/components/linkproto). The rules for
// what a commander puts in a frame are the consoles' (link/client.{h,cpp}), mirrored here rather
// than linked: client.cpp needs the generated policy headers (obs/bus_map.h includes
// obs/obs_spec.h, which `make policy` builds from the plant), and its Link and Intent own sockets
// and keyboard state. Each mirrored rule names its source.
#pragma once

#include <cstddef>
#include <cstdint>
#include <map>
#include <string>
#include <vector>

#include "linkproto/protocol.h"

namespace bipedd {

using linkproto::ArmResult;
using linkproto::LinkState;
using linkproto::Telemetry;

// -- timing ---------------------------------------------------------------------------------------
// No beacon for this long: State says NO_LINK (robo-control docs/interfaces.md section 5's 500 ms).
constexpr int64_t kNoLinkMs = 500;
// No beacon and no frame for this long, with a board address and the ARM level low: one stand
// frame, so the board, which beacons only to the sender of its last valid command frame
// (firmware/main/wifi_link.cpp, the Commander snapshot), beacons to this daemon again.
constexpr int64_t kRegisterMs = 2000;
// ARM held, and neither a beacon nor a frame for this long: twice the firmware's RELAX_MS, so a
// robot that is alive has gone limp by its own watchdog (STAND at kStaleMs, torque off at
// kRelaxMs) well before. The daemon then takes the robot as limp and drops its level, sending
// nothing; registration (ARM low) follows on its own schedule. While ARM is held the daemon never
// sends unprompted: a stand frame every 2 s would pet the watchdog of a robot it cannot hear, and
// put torque back on one already in RELAX.
constexpr int64_t kArmSilentMs = static_cast<int64_t>(2.0f * linkproto::kRelaxMs);
// A beacon younger than this is fresh: client.h kTlmLostMs, the adopt rule's "fresh beacon".
constexpr int64_t kFreshMs = 1000;
// ARM held but the robot BENCH this long after the level rose: the robot refused, rebooted or
// benched itself (client.h kArmSyncMs, client.cpp Intent::syncToRobot).
constexpr int64_t kArmSyncMs = 1500;
// The HOME level is held this many frames, this far apart (client.h kHomeFrames: 400 ms at 20 Hz).
constexpr int kHomeFrames = 8;
constexpr int64_t kHomeFrameMs = 50;
// No home verdict this long after the request: the robot's firmware may not know HOME, or the
// frames never arrived (client.cpp Intent::checkHome).
constexpr int64_t kHomeAnswerMs = 1500;
// A home is reported HOME_TIMEOUT if it has not ended this long after the request: the slow home
// takes 2.5-8 s, then each hip rolls out and back (docs/control-channel.md "Reset the servos").
constexpr int64_t kHomeTimeoutMs = 20000;
// The out-of-band stop is repeated as tools/estop.py repeats it: 100 Hz for 1 s (the robot's
// command mailbox is latest-wins).
constexpr int kStopFrames = 100;
constexpr int64_t kStopFrameMs = 10;

// Every frame asks for the joint, attitude and power blocks (levels, kept per commander by the
// firmware: wifi_link.cpp's Commander snapshot).
constexpr uint8_t kRequestBits = linkproto::kFlagPose | linkproto::kFlagAtt | linkproto::kFlagPwr;

// -- the intent channels (robo-control docs/interfaces.md section 3) ------------------------------
// Ranges from the generated command envelope (linkproto/cmd_envelope.h, `make envelope`); the
// robot clamps again (linkproto::Watchdog::accept). robo/robot.json carries the same table
// (tools/gen_robot_json.py, from the envelope's Python twin).
struct Channel {
    const char* name;
    float min;
    float max;
    float def;
    bool hold;
};

constexpr size_t kNumChannels = 8;
extern const Channel kChannels[kNumChannels];
// nullptr when the description has no such channel.
const Channel* findChannel(const std::string& name);

// The seven wire channels, after the description's ranges.
struct Setpoint {
    float vx = 0.0f;
    float vy = 0.0f;
    float wz = 0.0f;
    float crouch = 1.0f;
    float lift = 0.0f;
    float foot_dx = 0.0f;
    float foot_dz = 0.0f;
};

enum class ArmEdge {
    None,      // no arm value, or the same as before
    Recorded,  // the first arm value since a take or a home: recorded, never an edge
    Rise,      // 0 -> 1: arm
    Fall,      // 1 -> 0: bench
};

// The holder's channels between Intents: the held ones (crouch; the arm channel's last value)
// and the motion ones, which are zero unless an Intent carries them.
class IntentState {
public:
    struct Resolved {
        Setpoint sp;
        bool has_arm = false;
        bool arm = false;
        unsigned unknown = 0;   // channel names the description does not have
    };
    // One Intent's channels: absent motion channels are 0, absent held channels keep their value,
    // every value is clamped to its channel's range, and a non-finite value counts as absent.
    Resolved resolve(const std::map<std::string, float>& channels);
    // The arm channel's edge for this Intent (after resolve). The first arm value after a take or
    // a home is only recorded: taking control never arms or benches a robot (the firmware's own
    // "first frame from a sender never counts", docs/control-channel.md "Arming over the link").
    ArmEdge armEdge(const Resolved& r);
    // A take by the holder again: the next arm value is recorded, not acted on.
    void forgetArm() { arm_ = -1; }
    // HOME, a new holder, a release, an expiry: the held channels go back to where the robot
    // is (a home, or a stand frame, leaves it at standing height: crouch 1.0, the description's
    // home) and the arm channel's next value is recorded, not acted on.
    void resetHeld();
    float crouch() const { return crouch_; }

private:
    float crouch_ = 1.0f;
    int arm_ = -1;   // -1: nothing recorded since a take or a home
};

// -- frames ---------------------------------------------------------------------------------------
struct Frame {
    uint8_t flags = 0;
    float vx = 0.0f;
    float vy = 0.0f;
    float wz = 0.0f;
    float crouch = 1.0f;
    float lift = 0.0f;
    float foot_dx = 0.0f;
    float foot_dz = 0.0f;
};

// The wire's milli-units, saturated to an int16 (client.cpp milli, protocol.cpp milli).
int milli(float x);
bool extrasAtDefaults(const Frame& f);
// True when the setpoint moves the robot: a motion channel or an extended channel off its default,
// compared in the wire's milli-units.
bool commands(const Setpoint& sp);

// A relayed Intent's frame. client.cpp Intent::frame: the request bits, ARM = L; with the E-stop
// level ESTOP and nothing else; disarmed, a stand; armed, ENABLE exactly when the setpoint
// commands something (a crouch held at zero speed is a command, not a stand), and only then the
// channels and the extended ones.
Frame intentFrame(bool armed, bool estop, const Setpoint& sp);
// ENABLE off, motion zero, the extras at their defaults, ARM = L (ESTOP while the E-stop level is
// held), HOME when asked: release, expiry, pre-emption, registration, the home hold.
Frame standFrame(bool armed, bool estop, bool home);
// tools/estop.py's hard stop: STOP|ESTOP, ARM and ENABLE clear, a classic frame; plus the request
// bits, so the beacon keeps its blocks (the firmware takes them from every valid frame).
Frame stopFrame();
// Into `out` (linkproto::kCmdLenExt bytes): the 14 B frame when every extended channel is at its
// default, else the 24 B one (protocol.py encode_command; client.cpp Link::sendFull).
size_t encodeFrame(uint8_t* out, uint32_t seq, const Frame& f);
// encodeFrame() at `seq`, or at the next seq that makes a frame a byte stream cannot mistake: a 24 B
// frame whose first 14 bytes decode as a 14 B frame is cut there by the board's UART demux
// (linkproto::extFrameSplits, about 1 in 65536 frames), so it is never sent; the next seq is.
// `seq` is left one past the seq used. Every frame bipedd sends goes through it, on any transport.
size_t encodeFrameNext(uint8_t* out, uint32_t& seq, const Frame& f);

// -- what the beacon means ------------------------------------------------------------------------
// client.cpp Intent::adopt: any state but BENCH is armed (the loop holds the level, FALLEN and the
// pack states included); ESTOP is armed and E-stopped; BENCH, or no fresh beacon, is disarmed.
struct Adopted {
    bool armed = false;
    bool estop = false;
};
Adopted adopt(bool fresh, LinkState state);

// client.cpp Intent::syncToRobot: ARM held, a fresh beacon says BENCH, and the level has been up
// longer than kArmSyncMs: the robot refused, rebooted or benched itself.
bool armLost(bool armed, int64_t armed_since_ms, bool fresh, LinkState state, int64_t now_ms);

// One stand frame is due to register with the board: there is a board, the ARM level is low and
// no E-stop level is held (`level_low`), nothing else is on the wire (`busy`), no beacon for
// kRegisterMs (since `start_ms` when there never was one) and no frame for kRegisterMs. last_* are
// -1 for never.
bool registrationDue(bool have_board, bool level_low, bool busy, int64_t start_ms,
                     int64_t last_beacon_ms, int64_t last_frame_ms, int64_t now_ms);

// ARM held, and neither a beacon nor a sent frame for `silent_ms` (kArmSilentMs; since `start_ms`
// for one that never was): the robot is taken as limp and the level dropped. last_* are -1 for
// never.
bool armSilent(bool armed, int64_t start_ms, int64_t last_beacon_ms, int64_t last_frame_ms,
               int64_t now_ms, int64_t silent_ms);

// What the bus calls things.
const char* stateName(LinkState s);
const char* armResultName(ArmResult r);   // "UNKNOWN" for a value newer than this build
const char* battEventCode(uint8_t level); // BATT_WARN, BATT_LAND, BATT_SAFE; nullptr for 0
const char* battLevelName(uint8_t level); // OK, WARN, LANDING, SAFE, UNKNOWN
std::vector<std::string> powerFlagNames(uint8_t pwr_flags);
// The bench diagnostic byte as flags: RUN, CAL_OK (or NO_CAL), and the verdict's name.
std::vector<std::string> diagFlagNames(uint8_t diag);

// The bus joints in wire order (link/protocol.py JOINT_NAMES; obs/bus_map.h kBusJointNames).
extern const char* const kJointNames[linkproto::kNumJoints];
// "R_knee L_ankle" for the bits set in a servo_err mask; "bit<b>" past the bus.
std::string faultNames(uint32_t servo_err);

// -- the frames nobody's Intent asked for -----------------------------------------------------------
// The stop burst and the home hold, as functions of time.
//
// Each frame goes out at least one period after the frame before it, as actually sent (next = sent +
// period), never on an absolute timeline where a late frame is followed by a short catch-up gap. The
// firmware needs FRAMES seen by its control loop, not a duration: the radio task puts every command
// frame into a one-deep, latest-wins mailbox (firmware/main/wifi_link.cpp:167, xQueueOverwrite;
// link_task.cpp:307 creates it with depth 1), and the 50 Hz control loop (ctrl_task.cpp:38, 20 ms)
// drains it once a tick and feeds what it finds to the HOME latch (ctrl_task.cpp:497-524), which
// reacts to the 0 -> 1 edge of the frames it sees (linkproto/watchdog.cpp:111-119). Two frames inside
// one tick: the control loop sees only the second. So a catch-up after a stall could collapse the HOME
// frames and the falling one into one tick, the falling frame overwriting the rest: no edge, no
// Home. With kHomeFrameMs (50 ms, 2.5 ticks) between every two frames, each one is the mailbox's at a
// tick. The stop burst is out of band (wifi_link.cpp:163 takeOperatorStop: each stop frame is counted,
// none goes through the mailbox); its frames are spaced the same way so that, late or not, the burst
// keeps repeating the stop for at least kStopFrames * kStopFrameMs.
class Sequencer {
public:
    enum class Kind { None, Stop, Home, HomeFall };
    // kStopFrames stop frames, kStopFrameMs apart, the first now. A burst under way starts over;
    // a home hold under way ends.
    void startStop(int64_t now_ms);
    // kHomeFrames frames with HOME, kHomeFrameMs apart, the first now, then one without it, so
    // the level falls and the next request is an edge again (client.cpp sendIntent).
    void startHome(int64_t now_ms);
    // The frame to send now, if one is due (at most one per call).
    Kind due(int64_t now_ms);
    int64_t deadline() const;   // INT64_MAX when idle
    bool busy() const { return left_ > 0; }
    Kind kind() const { return busy() ? kind_ : Kind::None; }

private:
    Kind kind_ = Kind::None;
    int left_ = 0;
    int64_t next_ms_ = 0;
    int64_t period_ms_ = 0;
};

// A Home from request to verdict.
class HomeWatch {
public:
    enum class Outcome { None, Homed, Failed, TimedOut };
    // `verdict` is the bench verdict the latest beacon carries (have_verdict: the latest beacon
    // was BENCH), so a verdict standing from before the request is not taken as its answer.
    void start(int64_t now_ms, bool have_verdict, ArmResult verdict);
    void cancel() { active_ = false; }
    bool active() const { return active_; }
    // Each beacon. Homed on DISARMED_HOME, Failed on a home verdict that is final and not that
    // (HOME_NO_CAL, HOME_LOW_BATT, HOME_BUS_FAILED, HOME_NOT_REACHED, RAIL_DOWN). A verdict counts
    // once it is new: different from the one at the request, after HOME_PENDING, or older than
    // kHomeAnswerMs.
    Outcome onBeacon(int64_t now_ms, LinkState state, uint8_t diag);
    // TimedOut once `timeout_ms` has passed.
    Outcome onTick(int64_t now_ms, int64_t timeout_ms);
    // True once, kHomeAnswerMs after the request, when no home verdict has been seen.
    bool noAnswer(int64_t now_ms);
    bool sawVerdict() const { return saw_verdict_; }
    ArmResult lastVerdict() const { return last_; }
    int64_t startMs() const { return start_ms_; }

private:
    bool active_ = false;
    int64_t start_ms_ = 0;
    bool had_verdict_ = false;
    ArmResult at_start_ = ArmResult::kNone;
    bool moving_ = false;
    bool saw_verdict_ = false;
    bool said_no_answer_ = false;
    ArmResult last_ = ArmResult::kNone;
};

// -- the Pi's low-battery halt --------------------------------------------------------------------
// The pack's guard (battguard: 0 OK, 1 WARN, 2 LANDING, 3 SAFE, in the beacon's power block) ends with
// the BMS or the operator cutting the power; the Pi must have halted cleanly before that, or its SD
// card is at risk. bipedd has no privileges: it raises a request (a file in its RuntimeDirectory) and
// a root path unit powers the Pi off (pi/biped-halt.path). Nothing about it reaches the link.
constexpr uint8_t kHaltLevel = 2;        // LANDING or SAFE
constexpr int64_t kHaltHoldMs = 5000;    // held this long on fresh beacons

class HaltWatch {
public:
    // Each decoded beacon (which is fresh: it has just arrived). True exactly once in the watch's
    // life: when the power block has shown the guard at kHaltLevel or above on every beacon for
    // `hold_ms`. A beacon below kHaltLevel or without the power block ends the hold; two beacons
    // kFreshMs or more apart start it again from the later one (the level was not seen in between).
    bool onBeacon(int64_t now_ms, bool have_pwr, uint8_t batt, int64_t hold_ms);
    bool raised() const { return raised_; }

private:
    bool raised_ = false;
    bool holding_ = false;
    int64_t since_ms_ = 0;
    int64_t last_ms_ = -1;
};

// The halt request's one line: the level, the pack and the time, e.g.
// "battery guard LANDING (level 2) for 5000 ms, pack 10.512 V, 2026-12-08T17:30:15Z".
std::string haltLine(uint8_t level, uint16_t pack_mv, int64_t held_ms, const std::string& utc);

// -- events from the beacons ------------------------------------------------------------------------
struct LinkEvent {
    bool warning = false;
    std::string code;
    std::string text;
};

// Turns the beacon stream into the link's events: LINK_STATE, BENCH_REASON, BATT_*, SERVO_ERR and
// BOARD_RESTART.
class BeaconTracker {
public:
    // Appends this beacon's events to `out`; true when it shows the board restarted.
    bool onBeacon(const Telemetry& t, std::vector<LinkEvent>& out);

private:
    bool have_ = false;
    bool seen_running_ = false;   // a beacon that only a board that has run since boot sends
    LinkState state_ = LinkState::kBench;
    bool have_diag_ = false;
    uint8_t diag_ = 0;
    uint8_t batt_ = 0;
    uint32_t servo_err_ = 0;
};

}  // namespace bipedd
