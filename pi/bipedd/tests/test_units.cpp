// bipedd's pure half (src/link_rules, src/conf, src/instance_lock): what goes on the wire for each
// thing on the bus, what the beacons mean, the timers as functions of time, and the settings.
// Built and run by `make bipedd-test` under ASan/UBSan with BIPEDD_SANITIZE=1.
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <map>
#include <string>
#include <vector>

#include <unistd.h>

#include "beacon_stream.hpp"
#include "cli_rules.hpp"
#include "conf.hpp"
#include "instance_lock.hpp"
#include "link_rules.hpp"
#include "linkproto/framing.h"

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

    CliRate rate;
    for (int i = 0; i < kCliLinesPerWindow; ++i) CHECK(rate.allow(1000 + i));
    CHECK(!rate.allow(1500));
    CHECK(!rate.allow(1999));
    CHECK(rate.allow(2000));       // the first line has left the window
    CHECK(rate.allow(2001));       // and the second
    CHECK(!rate.allow(2001));
    CHECK(rate.allow(3100));
}

int main() {
    testChannelTable();
    testResolveDefaultsAndClamps();
    testArmEdges();
    testEnableRule();
    testFrameLengthsAndBytes();
    testEncodeFrameNext();
    testBeaconStream();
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
    testLock();
    testHaltWatch();
    testHaltLine();
    testWriteFileAtomic();
    testCliRules();
    std::printf("bipedd_units: %d checks, %d failed\n", g_checks, g_failed);
    return g_failed == 0 ? 0 : 1;
}
