// bipedd's pure half (src/link_rules, src/conf, src/instance_lock): what goes on the wire for each
// thing on the bus, what the beacons mean, the timers as functions of time, and the settings.
// Built and run by `make bipedd-test` under ASan/UBSan with BIPEDD_SANITIZE=1.
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <deque>
#include <map>
#include <string>
#include <vector>

#include <arpa/inet.h>
#include <fcntl.h>
#include <sys/stat.h>
#include <unistd.h>

#include "beacon_stream.hpp"
#include "cli_rules.hpp"
#include "conf.hpp"
#include "flight.hpp"
#include "instance_lock.hpp"
#include "link_rules.hpp"
#include "linkproto/framing.h"
#include "linkproto/leg_pose.h"
#include "udp_socket.hpp"
#include "wcli_client.hpp"

using namespace bipedd;
using linkproto::kFlagArm;
using linkproto::kFlagEnable;
using linkproto::kFlagEstop;
using linkproto::kFlagHome;
using linkproto::kFlagStop;

namespace {

int g_failed = 0;
int g_checks = 0;

#define CHECK(cond)                                                              \
    do {                                                                         \
        ++g_checks;                                                              \
        if (!(cond)) {                                                           \
            ++g_failed;                                                          \
            std::fprintf(stderr, "%s:%d: CHECK failed: %s\n", __FILE__, __LINE__, #cond); \
        }                                                                        \
    } while (0)

bool near(float a, float b) { return std::fabs(a - b) < 1e-6f; }

// -- channels -------------------------------------------------------------------------------------

void testChannelTable() {
    CHECK(findChannel("vx") != nullptr);
    CHECK(findChannel("nope") == nullptr);
    CHECK(near(findChannel("vx")->max, linkproto::kVFwdMax));
    CHECK(near(findChannel("vx")->min, -linkproto::kVBackMax));
    CHECK(near(findChannel("crouch")->def, 1.0f) && findChannel("crouch")->hold);
    CHECK(findChannel("arm")->hold && near(findChannel("arm")->def, 0.0f));
    CHECK(!findChannel("lift")->hold && !findChannel("wz")->hold);
    CHECK(near(findChannel("foot_dx")->max, linkproto::kFootDMax));
}

void testResolveDefaultsAndClamps() {
    IntentState st;
    auto r = st.resolve({{"vx", 5.0f}, {"wz", -9.0f}, {"crouch", 0.1f}, {"bogus", 1.0f}});
    CHECK(near(r.sp.vx, linkproto::kVFwdMax));
    CHECK(near(r.sp.wz, -linkproto::kWMax));
    CHECK(near(r.sp.crouch, linkproto::kCrouchMin));
    CHECK(r.unknown == 1);
    CHECK(!r.has_arm);
    // absent motion channels are 0; an absent held channel keeps its value
    r = st.resolve({});
    CHECK(near(r.sp.vx, 0.0f) && near(r.sp.wz, 0.0f));
    CHECK(near(r.sp.crouch, linkproto::kCrouchMin));
    // a non-finite value counts as absent
    r = st.resolve({{"vx", NAN}, {"crouch", INFINITY}});
    CHECK(near(r.sp.vx, 0.0f) && near(r.sp.crouch, linkproto::kCrouchMin));
    // resetHeld: back to standing height
    st.resetHeld();
    r = st.resolve({});
    CHECK(near(r.sp.crouch, 1.0f));
    r = st.resolve({{"foot_dz", 1.0f}, {"lift", -3.0f}, {"vy", -1.0f}});
    CHECK(near(r.sp.foot_dz, linkproto::kFootDMax) && near(r.sp.lift, -1.0f));
    CHECK(near(r.sp.vy, -linkproto::kVyMax));
}

// -- the arm channel's edges ------------------------------------------------------------------------

void testArmEdges() {
    IntentState st;
    auto edge = [&](std::map<std::string, float> ch) { return st.armEdge(st.resolve(ch)); };
    CHECK(edge({}) == ArmEdge::None);                 // no arm value: nothing
    CHECK(edge({{"arm", 1.0f}}) == ArmEdge::Recorded); // the first value after a take: recorded
    CHECK(edge({{"arm", 1.0f}}) == ArmEdge::None);
    CHECK(edge({{"arm", 0.0f}}) == ArmEdge::Fall);
    CHECK(edge({{"arm", 0.2f}}) == ArmEdge::None);     // nearer 0
    CHECK(edge({{"arm", 0.7f}}) == ArmEdge::Rise);
    CHECK(edge({}) == ArmEdge::None);                  // absent: held, no edge
    CHECK(edge({{"arm", 1.0f}}) == ArmEdge::None);
    st.forgetArm();
    CHECK(edge({{"arm", 0.0f}}) == ArmEdge::Recorded); // a take never benches
    CHECK(edge({{"arm", 1.0f}}) == ArmEdge::Rise);
    st.resetHeld();
    CHECK(edge({{"arm", 1.0f}}) == ArmEdge::Recorded); // after a home: recorded again
}

// -- frames ---------------------------------------------------------------------------------------

void testEnableRule() {
    Setpoint still;
    // disarmed: a stand whatever the setpoint (client.cpp Intent::frame)
    Setpoint go;
    go.vx = 0.3f;
    Frame f = intentFrame(false, false, go);
    CHECK((f.flags & kFlagEnable) == 0 && (f.flags & kFlagArm) == 0);
    CHECK((f.flags & kRequestBits) == kRequestBits);
    CHECK(near(f.vx, 0.0f));
    // armed and still: ENABLE off, extras at their defaults
    f = intentFrame(true, false, still);
    CHECK((f.flags & kFlagEnable) == 0 && (f.flags & kFlagArm) != 0);
    // armed and moving: ENABLE and the channels
    f = intentFrame(true, false, go);
    CHECK((f.flags & kFlagEnable) != 0 && near(f.vx, 0.3f));
    // a crouch held at zero speed is a command (ENABLE on, the 24 B frame)
    Setpoint low;
    low.crouch = 0.8f;
    f = intentFrame(true, false, low);
    CHECK((f.flags & kFlagEnable) != 0 && near(f.crouch, 0.8f));
    uint8_t wire[linkproto::kCmdLenExt];
    CHECK(encodeFrame(wire, 1, f) == linkproto::kCmdLenExt);
    // under a milli-unit is nothing
    Setpoint tiny;
    tiny.vx = 0.0004f;
    CHECK(!commands(tiny));
    tiny.vx = 0.0006f;
    CHECK(commands(tiny));
    // the E-stop level: ESTOP and the ARM level, nothing else
    f = intentFrame(true, true, go);
    CHECK((f.flags & kFlagEstop) != 0 && (f.flags & kFlagEnable) == 0 && (f.flags & kFlagArm) != 0);
    CHECK(near(f.vx, 0.0f));
}

void testFrameLengthsAndBytes() {
    uint8_t wire[linkproto::kCmdLenExt];
    Frame f = standFrame(true, false, false);
    CHECK(encodeFrame(wire, 7, f) == linkproto::kCmdLen);
    linkproto::Command c;
    CHECK(linkproto::decodeCommand(wire, linkproto::kCmdLen, c) == linkproto::Err::kOk);
    CHECK(c.seq == 7 && c.arm() && !c.enabled() && c.pose() && c.att() && c.pwr() && !c.home());
    // vx and wz ride the classic frame; anything else needs the extended one
    Setpoint sp;
    sp.vx = 0.3f;
    sp.wz = -0.5f;
    CHECK(encodeFrame(wire, 8, intentFrame(true, false, sp)) == linkproto::kCmdLen);
    sp.vy = 0.2f;
    const size_t n = encodeFrame(wire, 9, intentFrame(true, false, sp));
    CHECK(n == linkproto::kCmdLenExt);
    CHECK(linkproto::decodeCommand(wire, n, c) == linkproto::Err::kOk);
    CHECK(near(c.vy, 0.2f) && near(c.vx, 0.3f) && near(c.wz, -0.5f) && c.enabled());
    // home
    f = standFrame(false, false, true);
    CHECK(encodeFrame(wire, 10, f) == linkproto::kCmdLen);
    CHECK(linkproto::decodeCommand(wire, linkproto::kCmdLen, c) == linkproto::Err::kOk);
    CHECK(c.home() && !c.arm() && !c.enabled());
    // the hard stop: tools/estop.py's flags, plus the request bits
    f = stopFrame();
    CHECK(f.flags == (kFlagStop | kFlagEstop | kRequestBits));
    CHECK((f.flags & (kFlagArm | kFlagEnable)) == 0);
    CHECK(encodeFrame(wire, 11, f) == linkproto::kCmdLen);
    CHECK(milli(40.0f) == 32767 && milli(-40.0f) == -32768 && milli(0.0015f) == 2);
}

// A frame a byte stream cannot cut short (issue #395): the board's UART demux takes 14 bytes that
// decode as a frame of their own, so a 24 B frame whose prefix does is never sent; the next seq is.
void testEncodeFrameNext() {
    Setpoint sp;
    sp.vx = 0.3f;
    sp.vy = 0.2f;
    const Frame f = intentFrame(true, false, sp);
    uint8_t wire[linkproto::kCmdLenExt];
    // a seq at which the 24 B frame splits (about 1 in 65536)
    uint32_t bad = 0;
    bool found = false;
    for (uint32_t q = 0; q < 2000000u && !found; ++q) {
        CHECK(encodeFrame(wire, q, f) == linkproto::kCmdLenExt);
        if (linkproto::extFrameSplits(wire)) {
            bad = q;
            found = true;
        }
    }
    CHECK(found);
    uint32_t seq = bad;
    const size_t n = encodeFrameNext(wire, seq, f);
    CHECK(n == linkproto::kCmdLenExt && !linkproto::extFrameSplits(wire));
    linkproto::Command c;
    CHECK(linkproto::decodeCommand(wire, n, c) == linkproto::Err::kOk);
    CHECK(c.seq > bad && seq == c.seq + 1);
    // the board's demux takes it whole
    linkproto::Demux d;
    int frames = 0;
    for (size_t i = 0; i < n; ++i) {
        if (d.push(wire[i]) == linkproto::Demux::Event::kFrame) ++frames;
    }
    CHECK(frames == 1 && d.frameLen() == linkproto::kCmdLenExt);
    // an ordinary seq is used as it is, and a classic frame never moves it
    seq = bad + 1000;
    encodeFrameNext(wire, seq, f);
    CHECK(seq >= bad + 1001);
    seq = bad;
    CHECK(encodeFrameNext(wire, seq, standFrame(true, false, false)) == linkproto::kCmdLen && seq == bad + 1);
}

// -- the beacon on a serial stream ------------------------------------------------------------------

std::vector<uint8_t> beaconBytes(linkproto::LinkState state, bool att, bool pwr, bool joints, uint32_t seq) {
    linkproto::Telemetry t;
    t.seq_echo = seq;
    t.state = state;
    t.vbat_v = 11.4f;
    t.up_z = 1.0f;
    if (att) {
        t.have_att = 1;
        t.up_x = 0.1f;
    }
    if (pwr) {
        t.have_pwr = 1;
        t.pack_mv = 11400;
        t.batt = 1;
    }
    if (joints) {
        t.n_joints = static_cast<uint8_t>(linkproto::kNumJoints);
        for (size_t i = 0; i < linkproto::kNumJoints; ++i) t.joints[i] = 0.01f * static_cast<float>(i);
    }
    std::vector<uint8_t> out(linkproto::kTlmLenMax);
    out.resize(linkproto::encodeTelemetry(out.data(), t));
    return out;
}

void pushText(BeaconStream& s, const char* text, int64_t now) {
    s.push(reinterpret_cast<const uint8_t*>(text), std::strlen(text), now);
}

void testBeaconStream() {
    uint8_t out[linkproto::kTlmLenMax];
    const auto b41 = beaconBytes(linkproto::LinkState::kBench, true, true, false, 0x23);
    const auto b75 = beaconBytes(linkproto::LinkState::kLive, true, true, true, 9);
    const auto b31 = beaconBytes(linkproto::LinkState::kStand, false, false, false, 5);
    CHECK(b41.size() == linkproto::kTlmLenAttPwr && b75.size() == linkproto::kTlmLenMax && b31.size() == 31);

    // boot text, then a long frame and text right behind it: the frame comes out whole at once
    BeaconStream s;
    pushText(s, "ets Jun  8 2016 00:22:57\r\nbimo: boot\r\n", 0);
    s.push(b75.data(), b75.size(), 1);
    pushText(s, "balance ARMED\r\n", 1);
    CHECK(s.next(out, 1) == linkproto::kTlmLenMax);
    CHECK(std::memcmp(out, b75.data(), b75.size()) == 0);
    CHECK(s.next(out, 1) == 0);
    auto lines = s.takeLines();
    CHECK(lines.size() == 3 && lines[0] == "ets Jun  8 2016 00:22:57" && lines[1] == "bimo: boot" &&
          lines[2] == "balance ARMED");

    // a shorter frame with nothing behind it waits for the stream to settle: a longer frame could
    // still be arriving
    s.push(b41.data(), b41.size(), 100);
    CHECK(s.next(out, 100) == 0);
    CHECK(s.deadline() == 100 + BeaconStream::kSettleMs);
    CHECK(s.next(out, 100 + BeaconStream::kSettleMs - 1) == 0);
    CHECK(s.next(out, 100 + BeaconStream::kSettleMs) == linkproto::kTlmLenAttPwr);
    CHECK(std::memcmp(out, b41.data(), b41.size()) == 0);
    CHECK(s.deadline() == -1);

    // a frame in pieces, split anywhere, and inside a text line
    pushText(s, "cmd rx 12 ", 200);
    s.push(b31.data(), 2, 200);
    CHECK(s.next(out, 205) == 0);
    s.push(b31.data() + 2, 20, 210);
    CHECK(s.next(out, 215) == 0);
    s.push(b31.data() + 22, b31.size() - 22, 220);
    pushText(s, " bad 0\r\n", 221);
    CHECK(s.next(out, 221) == 0);   // 31 B and text: fewer than 75 bytes, not settled yet
    CHECK(s.next(out, 221 + BeaconStream::kSettleMs) == 31);
    CHECK(std::memcmp(out, b31.data(), b31.size()) == 0);
    CHECK(s.next(out, 221 + BeaconStream::kSettleMs) == 0);   // the text behind it
    lines = s.takeLines();
    CHECK(lines.size() == 1 && lines[0] == "cmd rx 12  bad 0");

    // back to back: each frame whole
    std::vector<uint8_t> two(b41);
    two.insert(two.end(), b75.begin(), b75.end());
    s.push(two.data(), two.size(), 300);
    CHECK(s.next(out, 300) == linkproto::kTlmLenAttPwr);
    CHECK(s.next(out, 300) == linkproto::kTlmLenMax);
    CHECK(std::memcmp(out, b75.data(), b75.size()) == 0);

    // a corrupted frame is text, and the next one still comes out
    std::vector<uint8_t> bad(b41);
    bad[10] ^= 0x01;
    s.push(bad.data(), bad.size(), 400);
    s.push(b31.data(), b31.size(), 400);
    pushText(s, "\n", 400);
    CHECK(s.next(out, 400 + BeaconStream::kSettleMs) == 31);
    CHECK(s.next(out, 400 + BeaconStream::kSettleMs) == 0);
    lines = s.takeLines();
    CHECK(!lines.empty() && lines[0].compare(0, 2, "BT") == 0);

    // a head's prefix at the end of text is held, then is text once the stream is quiet
    pushText(s, "B", 500);
    CHECK(s.next(out, 500) == 0 && s.deadline() == 500 + BeaconStream::kSettleMs);
    CHECK(s.next(out, 500 + BeaconStream::kSettleMs) == 0 && s.deadline() == -1);
    pushText(s, "us ok\n", 600);
    CHECK(s.next(out, 600) == 0);
    lines = s.takeLines();
    CHECK(lines.size() == 1 && lines[0] == "Bus ok");

    // non-printing bytes show as '.', and an endless line comes out in pieces
    const uint8_t noise[] = {0x00, 0xff, 'x', '\n'};
    s.push(noise, sizeof noise, 700);
    std::string longline(BeaconStream::kMaxLine + 5, 'a');
    longline += "\n";
    pushText(s, longline.c_str(), 700);
    CHECK(s.next(out, 700) == 0);
    lines = s.takeLines();
    CHECK(lines.size() == 3 && lines[0] == "..x" && lines[1].size() == BeaconStream::kMaxLine &&
          lines[2] == "aaaaa");
    CHECK(s.textBytes() > 0);
}

// The leg odometry's frame on the stream (LEG_ODOM=1 images): whole, told apart from the beacons, never text.
void testLegPoseStream() {
    uint8_t out[linkproto::kTlmLenMax];
    linkproto::LegPose p;
    p.valid = true;
    p.epoch = 77;
    p.x = 0.25f;
    p.y = p.yaw = 0.0f;
    std::vector<uint8_t> pose(linkproto::kLegPoseLen);
    linkproto::encodeLegPose(pose.data(), p);
    const auto b41 = beaconBytes(linkproto::LinkState::kBench, true, true, false, 0x23);
    const auto b75 = beaconBytes(linkproto::LinkState::kLive, true, true, true, 9);
    linkproto::LegPose got;

    // as the board sends them: a beacon and the pose right behind it, inside the CLI's text
    for (const auto& b : {b41, b75}) {
        BeaconStream s;
        pushText(s, "rec: ", 0);
        s.push(b.data(), b.size(), 0);
        s.push(pose.data(), pose.size(), 0);
        pushText(s, "on\r\n", 0);
        CHECK(s.next(out, BeaconStream::kSettleMs) == b.size());
        CHECK(std::memcmp(out, b.data(), b.size()) == 0);
        CHECK(s.next(out, BeaconStream::kSettleMs) == linkproto::kLegPoseLen);
        CHECK(linkproto::decodeLegPose(out, linkproto::kLegPoseLen, got) == linkproto::Err::kOk);
        CHECK(got.valid && got.epoch == 77 && got.x == 0.25f);
        CHECK(s.next(out, BeaconStream::kSettleMs) == 0);
        const auto lines = s.takeLines();
        CHECK(lines.size() == 1 && lines[0] == "rec: on");
    }

    // in pieces: it waits for the rest, and is out as soon as the last byte is in
    BeaconStream s;
    s.push(pose.data(), 1, 100);
    CHECK(s.next(out, 100) == 0);
    s.push(pose.data() + 1, 20, 105);
    CHECK(s.next(out, 110) == 0);
    s.push(pose.data() + 21, pose.size() - 21, 111);
    CHECK(s.next(out, 111) == linkproto::kLegPoseLen);

    // damaged: text, and the beacon behind it still comes out
    pose[20] ^= 0x01;
    s.push(pose.data(), pose.size(), 200);
    s.push(b75.data(), b75.size(), 200);
    CHECK(s.next(out, 200) == b75.size());
    pushText(s, "\n", 201);
    CHECK(s.next(out, 201) == 0);
    const auto lines = s.takeLines();
    CHECK(!lines.empty() && lines[0].compare(0, 2, "BO") == 0);
}

// -- the beacon -------------------------------------------------------------------------------------

void testAdopt() {
    CHECK(!adopt(false, LinkState::kLive).armed);   // no fresh beacon: disarmed
    for (LinkState s : {LinkState::kLive, LinkState::kStand, LinkState::kRelax, LinkState::kLowBattLand,
                        LinkState::kLowBattSafe, LinkState::kFallen}) {
        CHECK(adopt(true, s).armed && !adopt(true, s).estop);
    }
    CHECK(adopt(true, LinkState::kEstop).armed && adopt(true, LinkState::kEstop).estop);
    CHECK(!adopt(true, LinkState::kBench).armed && !adopt(true, LinkState::kBench).estop);
}

void testArmLost() {
    CHECK(!armLost(true, 0, true, LinkState::kBench, kArmSyncMs));       // not yet: the robot answers
    CHECK(armLost(true, 0, true, LinkState::kBench, kArmSyncMs + 1));
    CHECK(!armLost(true, 0, true, LinkState::kLive, 10000));
    CHECK(!armLost(true, 0, false, LinkState::kBench, 10000));            // not fresh
    CHECK(!armLost(false, 0, true, LinkState::kBench, 10000));
}

void testRegistration() {
    // no board: never
    CHECK(!registrationDue(false, true, false, 0, -1, -1, 100000));
    // board, never heard: after kRegisterMs from the start
    CHECK(!registrationDue(true, true, false, 0, -1, -1, kRegisterMs - 1));
    CHECK(registrationDue(true, true, false, 0, -1, -1, kRegisterMs));
    // then at most once every kRegisterMs
    CHECK(!registrationDue(true, true, false, 0, -1, kRegisterMs, 2 * kRegisterMs - 1));
    CHECK(registrationDue(true, true, false, 0, -1, kRegisterMs, 2 * kRegisterMs));
    // beacons flowing: never
    CHECK(!registrationDue(true, true, false, 0, 9900, -1, 10000));
    // beacons stopped 2 s ago
    CHECK(registrationDue(true, true, false, 0, 8000, -1, 10000));
    // a frame for an intent 1 s ago: not yet
    CHECK(!registrationDue(true, true, false, 0, 0, 9000, 10000));
    // a stop burst or a home hold under way: never
    CHECK(!registrationDue(true, true, true, 0, -1, -1, 100000));
    // ARM (or an E-stop level) held: never, however long the silence
    CHECK(!registrationDue(true, false, false, 0, -1, -1, 100000));
    CHECK(!registrationDue(true, false, false, 0, 8000, 0, 1000000));
}

void testArmSilent() {
    // twice the firmware's RELAX_MS, computed from linkproto's constant
    CHECK(kArmSilentMs == 10000);
    CHECK(kArmSilentMs == static_cast<int64_t>(2.0f * linkproto::kRelaxMs));
    // disarmed: never
    CHECK(!armSilent(false, 0, -1, -1, 1000000, kArmSilentMs));
    // armed, never heard, never sent: from the start
    CHECK(!armSilent(true, 0, -1, -1, kArmSilentMs - 1, kArmSilentMs));
    CHECK(armSilent(true, 0, -1, -1, kArmSilentMs, kArmSilentMs));
    // the later of the last beacon and the last frame counts
    CHECK(!armSilent(true, 0, 5000, -1, 5000 + kArmSilentMs - 1, kArmSilentMs));
    CHECK(armSilent(true, 0, 5000, -1, 5000 + kArmSilentMs, kArmSilentMs));
    CHECK(!armSilent(true, 0, 5000, 9000, 5000 + kArmSilentMs, kArmSilentMs));   // a holder's frame
    CHECK(armSilent(true, 0, 5000, 9000, 9000 + kArmSilentMs, kArmSilentMs));
    CHECK(!armSilent(true, 0, 9000, 5000, 9000 + kArmSilentMs - 1, kArmSilentMs));
    // the shortened test value
    CHECK(armSilent(true, 0, 1000, -1, 4000, 3000));
}

void testNames() {
    CHECK(std::string(stateName(LinkState::kLowBattLand)) == "VLAND");
    CHECK(std::string(stateName(LinkState::kFallen)) == "FALLEN");
    CHECK(std::string(stateName(static_cast<LinkState>(42))) == "UNKNOWN");
    CHECK(std::string(armResultName(ArmResult::kRailDown)) == "RAIL_DOWN");
    CHECK(std::string(armResultName(static_cast<ArmResult>(15))) == "UNKNOWN");
    CHECK(battEventCode(0) == nullptr && std::string(battEventCode(2)) == "BATT_LAND");
    CHECK(std::string(battEventCode(3)) == "BATT_SAFE");
    const auto p = powerFlagNames(linkproto::kPwrLite | linkproto::kPwrRailValid | 0x80u);
    CHECK(p.size() == 3 && p[0] == "PWR_LITE" && p[1] == "PWR_RAIL_VALID" && p[2] == "PWR_BIT7");
    const auto d = diagFlagNames(linkproto::packDiag(false, true, ArmResult::kRefusedGains));
    CHECK(d.size() == 2 && d[0] == "CAL_OK" && d[1] == "REFUSED_GAINS");
    CHECK(std::string(kJointNames[0]) == "R_hip_roll" && std::string(kJointNames[16]) == "L_elbow");
    CHECK(faultNames((1u << 2) | (1u << 20)) == "R_knee bit20");
}

// -- sequences in time ------------------------------------------------------------------------------

void testStopBurst() {
    Sequencer s;
    s.startStop(1000);
    int n = 0;
    for (int64_t t = 1000; t < 3000; ++t) {
        if (s.due(t) == Sequencer::Kind::Stop) ++n;
    }
    CHECK(n == kStopFrames);
    CHECK(!s.busy() && s.deadline() == INT64_MAX);
    // late (a loaded machine): no catch-up burst, still every frame
    s.startStop(0);
    CHECK(s.due(0) == Sequencer::Kind::Stop);
    CHECK(s.due(500) == Sequencer::Kind::Stop);
    CHECK(s.due(501) == Sequencer::Kind::None);
    CHECK(s.deadline() == 510);
    // late by less than a period: the next one a full period after it
    s.startStop(0);
    s.due(0);
    CHECK(s.due(kStopFrameMs + 7) == Sequencer::Kind::Stop);
    CHECK(s.deadline() == 2 * kStopFrameMs + 7);
}

void testHomeHold() {
    Sequencer s;
    s.startHome(0);
    std::vector<std::pair<int64_t, Sequencer::Kind>> got;
    for (int64_t t = 0; t < 2000; ++t) {
        const auto k = s.due(t);
        if (k != Sequencer::Kind::None) got.emplace_back(t, k);
    }
    CHECK(got.size() == static_cast<size_t>(kHomeFrames + 1));
    for (int i = 0; i < kHomeFrames; ++i) {
        CHECK(got[static_cast<size_t>(i)].second == Sequencer::Kind::Home);
        CHECK(got[static_cast<size_t>(i)].first == i * kHomeFrameMs);
    }
    CHECK(got.back().second == Sequencer::Kind::HomeFall);
    // late by less than a period (a loaded machine): the next frame is still a full period after
    // the one actually sent, never a catch-up the firmware's latest-wins mailbox could swallow
    s.startHome(0);
    CHECK(s.due(0) == Sequencer::Kind::Home);
    CHECK(s.due(kHomeFrameMs + 40) == Sequencer::Kind::Home);
    CHECK(s.deadline() == 2 * kHomeFrameMs + 40);
    CHECK(s.due(2 * kHomeFrameMs + 39) == Sequencer::Kind::None);
    // with stalls anywhere, every gap between two frames sent is at least kHomeFrameMs
    s.startHome(0);
    int64_t last = -1, t = 0;
    int sent = 0;
    while (s.busy()) {
        t += (t % 7 == 3) ? 93 : 1;   // now and then a 93 ms stall
        if (s.due(t) != Sequencer::Kind::None) {
            if (last >= 0) CHECK(t - last >= kHomeFrameMs);
            last = t;
            ++sent;
        }
    }
    CHECK(sent == kHomeFrames + 1);
    // a stop ends a home hold
    s.startHome(0);
    s.due(0);
    s.startStop(10);
    CHECK(s.kind() == Sequencer::Kind::Stop);
}

void testHomeWatch() {
    const uint8_t home = linkproto::packDiag(false, true, ArmResult::kDisarmedHome);
    const uint8_t pending = linkproto::packDiag(false, true, ArmResult::kHomePending);
    const uint8_t notReached = linkproto::packDiag(false, true, ArmResult::kHomeNotReached);
    const uint8_t accepted = linkproto::packDiag(false, true, ArmResult::kAccepted);
    HomeWatch w;
    // a fresh verdict
    w.start(0, true, ArmResult::kAccepted);
    CHECK(w.onBeacon(100, LinkState::kBench, accepted) == HomeWatch::Outcome::None);
    CHECK(w.onBeacon(200, LinkState::kBench, pending) == HomeWatch::Outcome::None);
    CHECK(w.onBeacon(3000, LinkState::kBench, home) == HomeWatch::Outcome::Homed);
    CHECK(!w.active());
    // a verdict standing from before the request counts only after HOME_PENDING ...
    w.start(0, true, ArmResult::kDisarmedHome);
    CHECK(w.onBeacon(100, LinkState::kBench, home) == HomeWatch::Outcome::None);
    CHECK(w.onBeacon(200, LinkState::kBench, pending) == HomeWatch::Outcome::None);
    CHECK(w.onBeacon(300, LinkState::kBench, home) == HomeWatch::Outcome::Homed);
    // ... or once kHomeAnswerMs has passed (the robot knew the answer all along)
    w.start(0, true, ArmResult::kDisarmedHome);
    CHECK(w.onBeacon(kHomeAnswerMs - 1, LinkState::kBench, home) == HomeWatch::Outcome::None);
    CHECK(w.onBeacon(kHomeAnswerMs, LinkState::kBench, home) == HomeWatch::Outcome::Homed);
    // a final failure ends it early
    w.start(0, false, ArmResult::kNone);
    CHECK(w.onBeacon(100, LinkState::kBench, notReached) == HomeWatch::Outcome::Failed);
    CHECK(w.lastVerdict() == ArmResult::kHomeNotReached);
    // no verdict: no answer at kHomeAnswerMs (once), timed out at the limit
    w.start(0, false, ArmResult::kNone);
    CHECK(!w.noAnswer(kHomeAnswerMs - 1));
    CHECK(w.noAnswer(kHomeAnswerMs));
    CHECK(!w.noAnswer(kHomeAnswerMs + 1));
    CHECK(w.onBeacon(5000, LinkState::kLive, home) == HomeWatch::Outcome::None);   // not BENCH
    CHECK(w.onTick(kHomeTimeoutMs - 1, kHomeTimeoutMs) == HomeWatch::Outcome::None);
    CHECK(w.onTick(kHomeTimeoutMs, kHomeTimeoutMs) == HomeWatch::Outcome::TimedOut);
    CHECK(!w.active() && !w.sawVerdict());
}

Telemetry beacon(LinkState s, uint8_t diag = 0) {
    Telemetry t;
    t.state = s;
    t.seq_echo = s == LinkState::kBench ? diag : 1234;
    return t;
}

bool has(const std::vector<LinkEvent>& ev, const std::string& code) {
    return std::any_of(ev.begin(), ev.end(), [&](const LinkEvent& e) { return e.code == code; });
}

void testBeaconTracker() {
    BeaconTracker tr;
    std::vector<LinkEvent> ev;
    const uint8_t none = linkproto::packDiag(false, true, ArmResult::kNone);
    const uint8_t acc = linkproto::packDiag(false, true, ArmResult::kAccepted);
    const uint8_t fall = linkproto::packDiag(false, true, ArmResult::kDisarmedFall);
    CHECK(!tr.onBeacon(beacon(LinkState::kBench, none), ev));
    CHECK(has(ev, "BENCH_REASON") && !has(ev, "LINK_STATE"));   // the first verdict is news
    ev.clear();
    CHECK(!tr.onBeacon(beacon(LinkState::kBench, none), ev));
    CHECK(ev.empty());
    CHECK(!tr.onBeacon(beacon(LinkState::kLive), ev));
    CHECK(has(ev, "LINK_STATE") && ev[0].text == "BENCH -> LIVE");
    ev.clear();
    CHECK(!tr.onBeacon(beacon(LinkState::kBench, fall), ev));
    CHECK(has(ev, "LINK_STATE") && has(ev, "BENCH_REASON"));
    ev.clear();
    CHECK(!tr.onBeacon(beacon(LinkState::kBench, acc), ev));
    CHECK(has(ev, "BENCH_REASON") && !has(ev, "LINK_STATE"));
    ev.clear();
    // NONE after anything else: the board restarted
    CHECK(tr.onBeacon(beacon(LinkState::kBench, none), ev));
    CHECK(has(ev, "BOARD_RESTART"));
    ev.clear();
    CHECK(!tr.onBeacon(beacon(LinkState::kBench, none), ev));
    // battery: a rising level, once
    Telemetry t = beacon(LinkState::kLive);
    t.have_pwr = 1;
    t.batt = 1;
    t.pack_mv = 10400;
    ev.clear();
    tr.onBeacon(t, ev);
    CHECK(has(ev, "BATT_WARN"));
    ev.clear();
    tr.onBeacon(t, ev);
    CHECK(!has(ev, "BATT_WARN"));
    t.batt = 3;
    tr.onBeacon(t, ev);
    CHECK(has(ev, "BATT_SAFE"));
    // servo faults: each change
    ev.clear();
    t.servo_err = 4;
    tr.onBeacon(t, ev);
    CHECK(has(ev, "SERVO_ERR"));
    ev.clear();
    tr.onBeacon(t, ev);
    CHECK(!has(ev, "SERVO_ERR"));
    t.servo_err = 0;
    tr.onBeacon(t, ev);
    CHECK(has(ev, "SERVO_ERR"));
}

// -- settings -------------------------------------------------------------------------------------

void testConf() {
    Conf c;
    std::string err;
    CHECK(parseConf("# a comment\n\nboard_host = robot.local  # trailing\nboard_port=4300\n", "p", c, err));
    CHECK(c.board.host == "robot.local" && c.board.port == 4300 && c.pi_halt);
    c = {};
    CHECK(parseConf("board_host = 192.168.2.90\n", "p", c, err) && c.board.port == 4210);
    c = {};
    CHECK(parseConf("board_host =\n", "p", c, err) && !c.board.configured());
    CHECK(!parseConf("board_hots = x\n", "/etc/biped.conf", c, err));
    CHECK(err == "/etc/biped.conf:1: bad setting: board_hots = x");
    CHECK(!parseConf("\nboard_port = 70000\n", "f", c, err) && err == "f:2: bad setting: board_port = 70000");
    CHECK(!parseConf("board_port = 0\n", "f", c, err));
    CHECK(!parseConf("board_port = -1\n", "f", c, err));
    CHECK(!parseConf("board_host = a b\n", "f", c, err));
    CHECK(!parseConf("board_host\n", "f", c, err));
    // a failed parse leaves the settings as they were
    c = {};
    CHECK(!parseConf("board_host = x\nwhat\n", "f", c, err) && !c.board.configured());
    CHECK(!parseConf("pi_halt = off\nwhat\n", "f", c, err) && c.pi_halt);
    // pi_halt: on (the default) or off, nothing else
    c = {};
    CHECK(parseConf("pi_halt = off\n", "f", c, err) && !c.pi_halt && !c.board.configured());
    CHECK(parseConf("pi_halt=on  # bench work over\n", "f", c, err) && c.pi_halt);
    for (const char* bad : {"pi_halt = no\n", "pi_halt = OFF\n", "pi_halt = 0\n", "pi_halt =\n", "pi_halt\n"}) {
        c = {};
        CHECK(!parseConf(bad, "f", c, err) && c.pi_halt);
    }
    // the shipped file (pi/biped.conf) sets nothing: every key is commented out
    c = {};
    CHECK(parseConf("# board_host = 192.168.2.90\n# board_port = 4210\n# pi_halt = off\n", "f", c, err));
    CHECK(!c.board.configured() && c.pi_halt);

    BoardAddress b;
    CHECK(parseBoard("127.0.0.1:5000", b) && b.host == "127.0.0.1" && b.port == 5000);
    CHECK(parseBoard("robot", b) && b.host == "robot" && b.port == 4210);
    CHECK(!parseBoard("", b) && !parseBoard(":4210", b) && !parseBoard("x:", b) && !parseBoard("x:99999", b));
    CHECK(!parseBoard("[::1]:4210", b));

    // board_uart (issue #395): a serial device instead of a host; one link only
    c = {};
    CHECK(parseConf("board_uart = /dev/serial0\n", "f", c, err));
    CHECK(c.board.configured() && c.board.serial() && c.board.uart == "/dev/serial0" && c.board.host.empty());
    CHECK(c.board.str() == "/dev/serial0");
    c = {};
    CHECK(parseConf("board_uart =\nboard_host = robot.local\n", "f", c, err) && !c.board.serial());
    c = {};
    CHECK(!parseConf("board_host = robot.local\nboard_uart = /dev/serial0\n", "/etc/biped.conf", c, err));
    CHECK(err == "/etc/biped.conf: board_host and board_uart are both set: one link only");
    CHECK(!c.board.configured());
    for (const char* bad : {"board_uart = serial0\n", "board_uart = /dev/../etc/x\n", "board_uart = /dev/a b\n",
                            "board_uart = /dev/\n", "board_uart = //dev/x\n", "board_uart = /\n"}) {
        c = {};
        CHECK(!parseConf(bad, "f", c, err) && !c.board.configured());
    }
    CHECK(validUartPath("/dev/ttyAMA0") && validUartPath("/tmp/pytest-1/board.pty"));
    CHECK(!validUartPath("") && !validUartPath("dev/x"));
    c = {};
    CHECK(parseConf("# board_uart = /dev/serial0\n", "f", c, err) && !c.board.configured());

    // wcli_key_file: an absolute path, may be empty (robo-control#132)
    c = {};
    CHECK(parseConf("wcli_key_file = /etc/biped-wcli.key\n", "f", c, err) && c.wcli_key_file == "/etc/biped-wcli.key");
    CHECK(!c.board.configured());
    c = {};
    CHECK(parseConf("wcli_key_file =\n", "f", c, err) && c.wcli_key_file.empty());
    for (const char* bad : {"wcli_key_file = key\n", "wcli_key_file = /etc/a b\n", "wcli_key_file = /../x\n"}) {
        c = {};
        CHECK(!parseConf(bad, "f", c, err) && c.wcli_key_file.empty());
    }
}

// The board's flight records (robo-control#134): the settings, the plan, the senders.
void testFlight() {
    Conf c;
    std::string err;
    CHECK(c.flight.on && c.flight.port == 4220 && c.flight.bind.empty() && c.flight.from.empty());
    CHECK(parseConf("flight_port = 4300\nflight_bind = 192.168.2.5\nflight_from = 192.168.2.90\n", "f", c, err));
    CHECK(c.flight.on && c.flight.port == 4300 && c.flight.bind == "192.168.2.5" && c.flight.from == "192.168.2.90");
    c = {};
    CHECK(parseConf("flight_port = off\n", "f", c, err) && !c.flight.on);
    CHECK(parseConf("flight_bind =\nflight_from =\n", "f", c, err) && c.flight.bind.empty());
    for (const char* bad : {"flight_port = 0\n", "flight_port = on\n", "flight_port = 70000\n",
                            "flight_bind = robot.local\n", "flight_from = 1.2.3\n", "flight_from = 1.2.3.256\n",
                            "flight_bind = 1.2.3.4:5\n"}) {
        c = {};
        CHECK(!parseConf(bad, "f", c, err) && c.flight.on && c.flight.port == 4220 && c.flight.from.empty());
    }
    CHECK(validIpv4("0.0.0.0") && validIpv4("127.0.0.2") && !validIpv4("") && !validIpv4("localhost"));

    BoardAddress none, udp, loop, uart;
    udp.host = "biped-board.local";
    loop.host = "127.0.0.1";
    uart.uart = "/dev/serial0";
    FlightConf fc;
    FlightPlan p = planFlight(none, fc);
    CHECK(!p.on && p.describe() == "off (no board)");
    p = planFlight(udp, fc);
    CHECK(p.on && p.port == 4220 && p.bind == "0.0.0.0" && p.from == FlightFrom::kBoard &&
          p.from_host == "biped-board.local");
    CHECK(p.describe() == "udp 0.0.0.0:4220 from biped-board.local (the board)");
    p = planFlight(loop, fc);
    CHECK(p.on && p.bind == "127.0.0.1" && p.from == FlightFrom::kBoard);   // a test never listens on the LAN
    p = planFlight(uart, fc);
    CHECK(p.on && p.bind == "0.0.0.0" && p.from == FlightFrom::kAny && p.from_host.empty());
    fc.from = "192.168.2.90";
    fc.bind = "192.168.2.5";
    p = planFlight(uart, fc);
    CHECK(p.from == FlightFrom::kPinned && p.from_host == "192.168.2.90" && p.bind == "192.168.2.5");
    CHECK(p.describe() == "udp 192.168.2.5:4220 from 192.168.2.90 (flight_from)");
    p = planFlight(udp, fc);
    CHECK(p.from == FlightFrom::kPinned);   // flight_from wins over the board's address
    fc.on = false;
    p = planFlight(udp, fc);
    CHECK(!p.on && p.describe() == "off (flight_port = off)");

    CHECK(flightMaxDatagram() == 576);
    CHECK(flightAddr(htonl(0x7f000001u), htons(4220)) == "127.0.0.1:4220");

    FlightSenders s;
    CHECK(s.note(1) == FlightSenders::Seen::kFirst && s.note(1) == FlightSenders::Seen::kKnown);
    CHECK(s.note(2) == FlightSenders::Seen::kNew && s.note(1) == FlightSenders::Seen::kKnown && s.count() == 2);
    for (uint32_t ip = 3; ip <= FlightSenders::kMax; ++ip) CHECK(s.note(ip) == FlightSenders::Seen::kNew);
    CHECK(s.note(1000) == FlightSenders::Seen::kOverflow);   // once
    CHECK(s.note(1001) == FlightSenders::Seen::kKnown && s.count() == FlightSenders::kMax);
}

void testKeyFile() {
    char dir[] = "/tmp/bipedd-units-XXXXXX";
    CHECK(::mkdtemp(dir) != nullptr);
    const std::string path = std::string(dir) + "/wcli.key";
    const auto write = [&](const std::string& text, unsigned mode) {
        ::unlink(path.c_str());   // a file left read-only by the last case
        FILE* f = std::fopen(path.c_str(), "w");
        CHECK(f != nullptr);
        if (f == nullptr) return;
        std::fputs(text.c_str(), f);
        std::fclose(f);
        CHECK(::chmod(path.c_str(), mode) == 0);
    };
    uint8_t key[kWcliKeyLen] = {};
    std::string err;
    CHECK(!readKeyFile(path, key, err) && err.find("No such file") != std::string::npos);
    std::string hex;
    for (int i = 0; i < 32; ++i) hex += i % 2 ? "aB" : "01";
    write(hex + "\n", 0600);
    CHECK(readKeyFile(path, key, err) && key[0] == 0x01 && key[1] == 0xab && key[31] == 0xab);
    write("  " + hex.substr(0, 32) + "\n" + hex.substr(32) + "  \n", 0400);   // whitespace is ignored
    CHECK(readKeyFile(path, key, err) && key[0] == 0x01);
    write(hex + "\n", 0640);
    CHECK(!readKeyFile(path, key, err) && err == path + " is open to others (mode 640): chmod 600 " + path);
    for (const std::string& bad : {hex.substr(2), hex + "00", hex.substr(2) + "zz", std::string()}) {
        write(bad, 0600);
        err.clear();
        CHECK(!readKeyFile(path, key, err) && err == path + ": a Wi-Fi CLI key is 64 hex digits");
    }
    ::unlink(path.c_str());
    ::rmdir(dir);
}

void testLock() {
    CHECK(lockName("127.0.0.1", 4210) == "bipedd-127.0.0.1-4210.lock");
    CHECK(lockName("a/b c", 1) == "bipedd-a_b_c-1.lock");
    CHECK(serialLockName("/dev/serial0") == "bipedd-serial_dev_serial0.lock");
    char dir[] = "/tmp/bipedd-units-XXXXXX";
    CHECK(::mkdtemp(dir) != nullptr);
    const std::string path = std::string(dir) + "/x.lock";
    std::string err;
    {
        InstanceLock a;
        InstanceLock b;
        CHECK(a.acquire(path, err));
        CHECK(!b.acquire(path, err));
        CHECK(err.find("another bipedd") != std::string::npos);
    }
    InstanceLock c;   // released with its holder
    CHECK(c.acquire(path, err));
    ::unlink(path.c_str());
    ::rmdir(dir);
    ::setenv("RUNTIME_DIRECTORY", "/run/bipedd:/run/other", 1);
    CHECK(runtimeDir() == "/run/bipedd");
    CHECK(serviceRuntimeDir() == "/run/bipedd");
    ::unsetenv("RUNTIME_DIRECTORY");
    // the halt request goes into the service's directory only, never XDG_RUNTIME_DIR or /tmp
    ::setenv("XDG_RUNTIME_DIR", "/run/user/1000", 1);
    CHECK(runtimeDir() == "/run/user/1000");
    CHECK(serviceRuntimeDir().empty());
    ::setenv("RUNTIME_DIRECTORY", "", 1);
    CHECK(serviceRuntimeDir().empty());
    ::unsetenv("RUNTIME_DIRECTORY");
}

// -- the Pi's low-battery halt --------------------------------------------------------------------

void testHaltWatch() {
    const int64_t hold = kHaltHoldMs;
    // held on every beacon (10 Hz) for the hold time: raised once, at the beacon that completes it
    {
        HaltWatch w;
        int raised = 0;
        int64_t at = -1;
        for (int64_t t = 0; t <= 9000; t += 100) {
            if (w.onBeacon(t, true, 2, hold)) {
                ++raised;
                at = t;
            }
        }
        CHECK(raised == 1 && at == hold && w.raised());
    }
    // SAFE counts as LANDING does; WARN and OK never
    {
        HaltWatch w;
        bool r = false;
        for (int64_t t = 0; t <= hold; t += 100) r = w.onBeacon(t, true, 3, hold) || r;
        CHECK(r);
        HaltWatch x;
        r = false;
        for (int64_t t = 0; t <= 3 * hold; t += 100) r = x.onBeacon(t, true, 1, hold) || r;
        CHECK(!r && !x.raised());
    }
    // a level below LANDING before the hold is over starts it again
    {
        HaltWatch w;
        bool r = false;
        for (int64_t t = 0; t < hold - 100; t += 100) r = w.onBeacon(t, true, 2, hold) || r;
        r = w.onBeacon(hold - 100, true, 1, hold) || r;
        for (int64_t t = hold; t < 2 * hold; t += 100) r = w.onBeacon(t, true, 2, hold) || r;
        CHECK(!r);
        CHECK(w.onBeacon(2 * hold, true, 2, hold));
    }
    // a beacon without the power block says nothing about the level: it ends the hold too
    {
        HaltWatch w;
        bool r = false;
        for (int64_t t = 0; t < hold; t += 100) r = w.onBeacon(t, t != 2500, 2, hold) || r;
        r = w.onBeacon(hold, true, 2, hold) || r;
        CHECK(!r);
    }
    // a gap of kFreshMs or more between beacons (stale, or no beacon) starts the hold again from the
    // beacon after it; a shorter one does not
    {
        HaltWatch w;
        CHECK(!w.onBeacon(0, true, 2, hold));
        CHECK(!w.onBeacon(hold - 100, true, 2, hold));       // one gap of hold-100 ms: >= kFreshMs
        CHECK(!w.onBeacon(hold, true, 2, hold));              // 100 ms after the restart
        bool r = false;
        int64_t at = -1;
        for (int64_t t = hold + 100; t <= 3 * hold; t += 100) {
            if (w.onBeacon(t, true, 2, hold)) {
                r = true;
                at = t;
            }
        }
        CHECK(r && at == (hold - 100) + hold);
        HaltWatch y;
        CHECK(!y.onBeacon(0, true, 2, hold));
        CHECK(!y.onBeacon(kFreshMs - 1, true, 2, hold));
        bool ry = false;
        for (int64_t t = kFreshMs + 99; t <= hold + 100; t += 100) ry = y.onBeacon(t, true, 2, hold) || ry;
        CHECK(ry);   // gaps under kFreshMs keep the hold
    }
    // a shorter hold (the suite's --halt-hold-ms)
    {
        HaltWatch w;
        CHECK(!w.onBeacon(0, true, 2, 1000));
        CHECK(!w.onBeacon(900, true, 2, 1000));
        CHECK(w.onBeacon(1000, true, 2, 1000));
        CHECK(!w.onBeacon(1100, true, 2, 1000));
    }
}

void testHaltLine() {
    CHECK(haltLine(2, 10512, 5000, "2026-12-08T17:30:15Z") ==
          "battery guard LANDING (level 2) for 5000 ms, pack 10.512 V, 2026-12-08T17:30:15Z");
    CHECK(haltLine(3, 0, 5000, "t") == "battery guard SAFE (level 3) for 5000 ms, pack not read, t");
    CHECK(haltLine(2, 9005, 1000, "t") == "battery guard LANDING (level 2) for 1000 ms, pack 9.005 V, t");
    CHECK(haltLine(2, 10512, 5000, "t").find('\n') == std::string::npos);
}

void testWriteFileAtomic() {
    char dir[] = "/tmp/bipedd-units-XXXXXX";
    CHECK(::mkdtemp(dir) != nullptr);
    const std::string path = std::string(dir) + "/halt-request";
    std::string err;
    CHECK(writeFileAtomic(dir, kHaltRequestName, "first line", err));
    CHECK(writeFileAtomic(dir, kHaltRequestName, "the line", err));   // replaces it whole
    FILE* f = std::fopen(path.c_str(), "r");
    CHECK(f != nullptr);
    if (f != nullptr) {
        char buf[64] = {};
        const size_t n = std::fread(buf, 1, sizeof buf - 1, f);
        std::fclose(f);
        CHECK(std::string(buf, n) == "the line\n");
    }
    CHECK(::access((std::string(dir) + "/.halt-request.tmp").c_str(), F_OK) != 0);   // no leftover
    ::unlink(path.c_str());
    ::rmdir(dir);
    // a directory that does not exist: false, with the reason, nothing created
    CHECK(!writeFileAtomic(dir, kHaltRequestName, "x", err));
    CHECK(err.find("cannot create") != std::string::npos);
}

}  // namespace

// The board's command line: which lines go out, the bytes on UART0, the rate (cli_rules.hpp).
void testCliRules() {
    CHECK(kCliMaxLine == 192);
    CHECK(cliLineProblem("tether").empty());
    CHECK(cliLineProblem("cal set 3 0.25").empty());
    CHECK(cliLineProblem(std::string(192, 'x')).empty());
    CHECK(cliLineProblem("~ ok").empty());
    CHECK(cliLineProblem("B").empty());
    CHECK(cliLineProblem("BMX").find("command frame") != std::string::npos);
    CHECK(cliLineProblem("BM").find("command frame") != std::string::npos);
    CHECK(cliLineProblem("bm ok").empty());
    CHECK(cliLineProblem("").find("empty") != std::string::npos);
    CHECK(cliLineProblem(std::string(193, 'x')).find("193 characters") != std::string::npos);
    CHECK(cliLineProblem("stat\n").find("0x0a") != std::string::npos);
    CHECK(cliLineProblem("st\rat").find("0x0d") != std::string::npos);
    CHECK(cliLineProblem("a\tb").find("0x09") != std::string::npos);
    CHECK(cliLineProblem(std::string("a\0b", 3)).find("0x00") != std::string::npos);
    CHECK(cliLineProblem("x\x7f").find("0x7f") != std::string::npos);
    CHECK(cliLineProblem("caf\xc3\xa9").find("0xc3") != std::string::npos);

    // On the board's demux the bytes are blank lines and then exactly the line, whatever it held before:
    // nothing, part of a line, or a command frame cut short.
    const std::string bytes = serialCliBytes("tether");
    CHECK(bytes == std::string(linkproto::kCmdLenExt, '\n') + "tether\n");
    const auto lines = [](const std::string& before, const std::string& wire) {
        linkproto::Demux d;
        std::vector<std::string> out;
        for (const char c : before + wire) {
            if (d.push(static_cast<uint8_t>(c)) == linkproto::Demux::Event::kLine) out.emplace_back(d.line());
        }
        return out;
    };
    CHECK(lines("", bytes) == std::vector<std::string>{"tether"});
    CHECK((lines("stat", bytes) == std::vector<std::string>{"stat", "tether"}));
    uint8_t frame[linkproto::kCmdLenExt];
    linkproto::Command c{};
    c.seq = 7;
    const size_t n = linkproto::encodeCommandExt(frame, c);
    CHECK(n == linkproto::kCmdLenExt);
    for (size_t cut = 1; cut < n; ++cut) {
        const std::string partial(reinterpret_cast<const char*>(frame), cut);
        const auto got = lines(partial, bytes);
        CHECK(!got.empty() && got.back() == "tether");
    }

    // The UART's mode rule: never `run`; while the robot runs, only the status reads the Wi-Fi CLI takes armed.
    for (const char* run : {"run", "run 3", "  run", "run\tx"}) {
        CHECK(cliModeProblem(run, false).find("`arm` channel") != std::string::npos);
        CHECK(cliModeProblem(run, true).find("`arm` channel") != std::string::npos);
    }
    for (const char* bench : {"runs", "rerun", "tether", "bench", "torque off", "move 3 2048", "pose stand",
                              "cal set 3 0.25", "track play", "stat"}) {
        CHECK(cliModeProblem(bench, false).empty());
    }
    for (const char* status : {"stat", "stat x", "help", "ntp", "batt", "cal", "cal show", "rec status", "wcli"}) {
        CHECK(cliModeProblem(status, true).empty());
    }
    for (const char* armed : {"torque off", "move 3 2048", "pose stand", "bench", "tether", "cal set 3 0.25",
                              "track play", "batt reset", "wifi a b"}) {
        CHECK(cliModeProblem(armed, true).find("the robot is armed: only status reads") == 0);
    }

    CliRate rate;
    for (int i = 0; i < kCliLinesPerWindow; ++i) CHECK(rate.allow(1000 + i));
    CHECK(!rate.allow(1500));
    CHECK(!rate.allow(1999));
    CHECK(rate.allow(2000));       // the first line has left the window
    CHECK(rate.allow(2001));       // and the second
    CHECK(!rate.allow(2001));
    CHECK(rate.allow(3100));
}

// The Wi-Fi CLI client against the firmware's own session logic (wcli::Server), in process: datagrams pass by
// hand, every Nth one dropped when asked, the executor a fake CLI that answers "pong <word>" (or refuses "nope").
struct WcliRig {
    struct Tx final : wcli::Tx {
        std::vector<std::vector<uint8_t>> out;
        std::deque<std::pair<uint32_t, std::string>> queued;
        void send(const wcli::Peer&, const uint8_t* b, size_t n) override { out.emplace_back(b, b + n); }
        bool submit(uint32_t seq, const char* line) override {
            if (!queued.empty()) return false;
            queued.emplace_back(seq, line);
            return true;
        }
    };
    uint8_t key[wcli::kKeyLen] = {};
    wcli::Server srv;
    Tx tx;
    WcliClient cli;
    WcliClient::Io io;   // everything the client produced, accumulated
    std::vector<std::string> lines;
    std::vector<uint64_t> tags;   // the line_seq each output line is attributed to
    std::vector<WcliClient::Note> notes;
    std::map<std::string, int> runs;   // executions per line
    int64_t now = 1000;
    uint64_t nonce = 0x1234;
    int drop_every = 0;
    bool refuse = false;

    static const uint8_t* keyBytes(uint8_t* k, uint8_t fill) {
        for (size_t i = 0; i < wcli::kKeyLen; ++i) k[i] = static_cast<uint8_t>(fill + i);
        return k;
    }
    explicit WcliRig(uint8_t client_fill = 7, uint8_t server_fill = 7) : cli(keyBytes(key, client_fill)) {
        uint8_t k[wcli::kKeyLen];
        srv.setKey(keyBytes(k, server_fill));
    }
    uint64_t rng = 0x2545F4914F6CDD1Dull;
    // About one datagram in `drop_every` lost, at random (a fixed seed): a strict period can fall in step with the
    // session's own rhythm and lose the same datagram every time.
    bool drop() {
        if (drop_every <= 0) return false;
        rng ^= rng << 13;
        rng ^= rng >> 7;
        rng ^= rng << 17;
        return rng % static_cast<uint64_t>(drop_every) == 0;
    }
    void collect() {
        for (auto& d : io.send) {
            if (!drop()) srv.onDatagram(d.data(), d.size(), wcli::Peer{0x7f000001u, 5555}, static_cast<uint32_t>(now),
                                        ++nonce * 0x9E3779B97F4A7C15ull, tx);
        }
        io.send.clear();
        for (auto& l : io.lines) {
            lines.push_back(l.text);
            tags.push_back(l.line.line_seq);
        }
        io.lines.clear();
        for (auto& n : io.notes) notes.push_back(n);
        io.notes.clear();
    }
    void step() {
        now += 10;
        cli.tick(now, ++nonce, io);
        collect();
        while (!tx.queued.empty()) {
            const auto [seq, text] = tx.queued.front();
            tx.queued.pop_front();
            if (!srv.beginCommand(seq)) continue;
            ++runs[text];
            const std::string out = refuse ? "nope: refused\r\n" : "pong " + text.substr(text.find(' ') + 1) + "\r\n";
            srv.output(out.data(), out.size(), static_cast<uint32_t>(now));
            srv.endCommand(seq, refuse ? wcli::kOutRefused : uint16_t{0});
        }
        srv.flush();
        srv.pump(tx, 8);
        for (auto& d : tx.out) {
            if (!drop()) cli.onDatagram(d.data(), d.size(), now, io);
        }
        tx.out.clear();
        collect();
    }
    void run(int64_t ms) {
        for (const int64_t end = now + ms; now < end;) step();
    }
    void line(const std::string& text, uint64_t seq) {
        CHECK(cli.submit({text, "alice", seq}, now, ++nonce, io));
        collect();
    }
};

void testWcliClient() {
    {
        WcliRig r;
        CHECK(!r.cli.active() && !r.cli.paired());
        r.line("ping a", 1);
        CHECK(r.cli.active() && !r.cli.paired());
        r.run(1000);
        CHECK(r.cli.paired() && r.cli.badDatagrams() == 0 && r.cli.lostChunks() == 0);
        CHECK(r.lines == std::vector<std::string>{"pong a"});
        CHECK(r.runs["ping a"] == 1);
        CHECK(r.notes.empty());
        r.line("ping b", 2);
        r.line("ping c", 3);
        r.run(1000);
        CHECK((r.lines == std::vector<std::string>{"pong a", "pong b", "pong c"}));
        CHECK((r.tags == std::vector<uint64_t>{1, 2, 3}));   // queued together, each reply names its line
        CHECK(r.srv.counters().sessions == 1);   // one session for all three
        r.run(WcliClient::kListenMs + 1000);    // let go after the listening time
        CHECK(!r.cli.active());
        r.line("ping d", 4);                      // a fresh session
        r.run(1000);
        CHECK(r.lines.back() == "pong d" && r.srv.counters().sessions == 2);
    }
    {
        // About a third of the datagrams lost, both ways: each line runs exactly once, its output arrives whole.
        WcliRig r;
        r.drop_every = 3;
        for (int i = 0; i < 6; ++i) r.line("ping " + std::to_string(i), 10u + static_cast<uint64_t>(i));
        r.run(8000);
        CHECK(r.lines.size() == 6);
        for (int i = 0; i < 6; ++i) {
            CHECK(r.runs["ping " + std::to_string(i)] == 1);
            const auto it = std::find(r.lines.begin(), r.lines.end(), "pong " + std::to_string(i));
            CHECK(it != r.lines.end());
            if (it != r.lines.end()) CHECK(r.tags[static_cast<size_t>(it - r.lines.begin())] == 10u + static_cast<uint64_t>(i));
        }
        CHECK(r.notes.empty());
    }
    {
        // A different key: no session, the line is not sent, and says so.
        WcliRig r(7, 9);
        r.line("ping a", 1);
        r.run(WcliClient::kSessionMs + 500);
        CHECK(r.notes.size() == 1 && r.notes[0].code == "CLI_DENIED" && r.notes[0].line.line_seq == 1);
        CHECK(r.notes[0].text.find("no Wi-Fi CLI session") != std::string::npos);
        CHECK(r.runs.empty() && !r.cli.active());
        CHECK(r.srv.counters().rx_bad > 0);
    }
    {
        // The board refuses the line over Wi-Fi: its reason comes back as output, and a CLI_DENIED.
        WcliRig r;
        r.refuse = true;
        r.line("run", 1);
        r.run(1000);
        CHECK(r.lines == std::vector<std::string>{"nope: refused"});
        CHECK(r.notes.size() == 1 && r.notes[0].code == "CLI_DENIED");
    }
    {
        // The board's session ends while a line is out (another client paired, a reboot): CLI_LOST, never re-sent;
        // the line waiting behind it goes into a fresh session.
        WcliRig r;
        r.line("ping a", 1);
        r.run(500);
        r.tx.queued.clear();
        r.srv.dropSession();
        r.line("ping b", 2);   // goes out while the board has no session: STALE
        r.line("ping c", 3);
        r.run(3000);
        CHECK(!r.notes.empty() && r.notes[0].code == "CLI_LOST" && r.notes[0].line.line_seq == 2);
        CHECK(r.runs["ping b"] == 0 && r.runs["ping c"] == 1);
        CHECK(r.lines.back() == "pong c");
    }
    {
        WcliRig r;
        for (uint64_t i = 0; i <= WcliClient::kMaxQueue; ++i) CHECK(r.cli.submit({"ping x", "a", i}, r.now, 1, r.io));
        CHECK(!r.cli.submit({"ping y", "a", 99}, r.now, 1, r.io));
    }
}

void testUdpSocket() {
    const int fd = openUdpSocket();
    CHECK(fd >= 0);
    CHECK((::fcntl(fd, F_GETFL) & O_NONBLOCK) != 0);
    CHECK((::fcntl(fd, F_GETFD) & FD_CLOEXEC) != 0);
    ::close(fd);
}

int main() {
    testUdpSocket();
    testChannelTable();
    testResolveDefaultsAndClamps();
    testArmEdges();
    testEnableRule();
    testFrameLengthsAndBytes();
    testEncodeFrameNext();
    testBeaconStream();
    testLegPoseStream();
    testAdopt();
    testArmLost();
    testRegistration();
    testArmSilent();
    testNames();
    testStopBurst();
    testHomeHold();
    testHomeWatch();
    testBeaconTracker();
    testConf();
    testKeyFile();
    testFlight();
    testLock();
    testHaltWatch();
    testHaltLine();
    testWriteFileAtomic();
    testCliRules();
    testWcliClient();
    std::printf("bipedd_units: %d checks, %d failed\n", g_checks, g_failed);
    return g_failed == 0 ? 0 : 1;
}
