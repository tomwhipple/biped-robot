// The C++ link protocol vs. link/protocol.py's own output.
//
// Every vector in protocol_vectors.h was produced by running the Python
// reference; nothing here was typed by hand except the CCITT-FALSE check
// value, which is the one number the whole chain can be diffed against.
#include <stdint.h>
#include <initializer_list>
#include <string.h>

#include "linkproto/framing.h"
#include "linkproto/leg_pose.h"
#include "linkproto/protocol.h"
#include "linkproto/watchdog.h"
#include "test_util.h"
#include <vectors/cmd_envelope_vectors.h>
#include "vectors/protocol_vectors.h"

using namespace linkproto;
namespace V = protocol_vectors;
namespace E = envelope_vectors;

namespace {

const char* errName(Err e) {
    switch (e) {
        case Err::kOk: return "kOk";
        case Err::kBadLength: return "kBadLength";
        case Err::kBadMagic: return "kBadMagic";
        case Err::kBadVersion: return "kBadVersion";
        case Err::kBadCrc: return "kBadCrc";
        case Err::kBadState: return "kBadState";
    }
    return "?";
}

const char* stateName(LinkState s) {
    switch (s) {
        case LinkState::kLive: return "kLive";
        case LinkState::kStand: return "kStand";
        case LinkState::kRelax: return "kRelax";
        case LinkState::kEstop: return "kEstop";
        case LinkState::kLowBattLand: return "kLowBattLand";
        case LinkState::kLowBattSafe: return "kLowBattSafe";
        case LinkState::kFallen: return "kFallen";
        case LinkState::kBench: return "kBench";
    }
    return "?";
}

void testCrc() {
    // docs/control-channel.md: "so a C port can be diffed against a number
    // rather than against 'whatever Python said'."
    CHECK_EQ(crc16Ccitt(reinterpret_cast<const uint8_t*>("123456789"), 9),
             0x29B1);
    for (size_t i = 0; i < V::kNumCrc; ++i) {
        const uint8_t* p = reinterpret_cast<const uint8_t*>(V::kCrc[i].text);
        CHECK_EQ(crc16Ccitt(p, V::kCrc[i].len), V::kCrc[i].crc);
    }
}

void testCommandFrames() {
    for (size_t i = 0; i < V::kNumCmd; ++i) {
        const auto& c = V::kCmd[i];
        uint8_t wire[kCmdLen];
        CHECK_EQ(encodeCommand(wire, c.seq, c.vx, c.wz, c.flags), kCmdLen);
        CHECK_BYTES(wire, c.wire, kCmdLen);

        Command got{};
        CHECK_EQ(static_cast<int>(decodeCommand(c.wire, kCmdLen, got)),
                 static_cast<int>(Err::kOk));
        CHECK_EQ(got.seq, c.seq);
        CHECK_EQ(got.flags, c.flags);
        // Milli-unit quantisation is exactly representable in float, so this
        // is an equality, not an epsilon.
        CHECK_NEAR(got.vx, c.dec_vx, 0.0);
        CHECK_NEAR(got.wz, c.dec_wz, 0.0);
    }
}

void testExtendedCommandFrames() {
    for (size_t i = 0; i < V::kNumCmdExt; ++i) {
        const auto& c = V::kCmdExt[i];
        // decode (the python wire image; 14 B short frames included --
        // extras must come back at the trained defaults)
        Command got{};
        CHECK_EQ(static_cast<int>(decodeCommand(c.wire, c.wire_len, got)),
                 static_cast<int>(Err::kOk));
        CHECK_EQ(got.seq, c.seq);
        CHECK_EQ(got.flags, c.flags);
        CHECK_NEAR(got.vx, c.dec[0], 0.0);
        CHECK_NEAR(got.wz, c.dec[1], 0.0);
        CHECK_NEAR(got.vy, c.dec[2], 0.0);
        CHECK_NEAR(got.crouch, c.dec[3], 0.0);
        CHECK_NEAR(got.lift, c.dec[4], 0.0);
        CHECK_NEAR(got.foot_dx, c.dec[5], 0.0);
        CHECK_NEAR(got.foot_dz, c.dec[6], 0.0);

        // encode: the firmware's ext encoder must reproduce python's long
        // frames byte for byte (python emits SHORT frames when the extras
        // are at defaults -- those roundtrip through decode only)
        if (c.wire_len == kCmdLenExt) {
            Command src{};
            src.seq = c.seq;
            src.flags = c.flags;
            src.vx = c.vx;
            src.wz = c.wz;
            src.vy = c.vy;
            src.crouch = c.crouch;
            src.lift = c.lift;
            src.foot_dx = c.fdx;
            src.foot_dz = c.fdz;
            uint8_t wire[kCmdLenExt];
            CHECK_EQ(encodeCommandExt(wire, src), kCmdLenExt);
            CHECK_BYTES(wire, c.wire, kCmdLenExt);
        }

    }
}

void testWatchdogExtChannels() {
    // Not vector-driven: the ext channels ride the same accept/decay path as
    // vx/wz, so a short script checks storage, ENABLE gating and stale decay.
    Watchdog dog;
    Command pkt{};
    pkt.seq = 1;
    pkt.flags = kFlagEnable;
    const float vx = 0.5f * (kVFwdMin + kVFwdMax);
    pkt.vx = vx;
    pkt.lift = -1.0f;
    pkt.foot_dx = 0.03f;
    // a crouch inside the trained range (the envelope's own floor, kCrouchMin,
    // may be 1: a run trained at full height only)
    const float crouch = 0.5f * (kCrouchMin + 1.0f);
    pkt.crouch = crouch;
    CHECK_EQ(dog.accept(pkt, 0.0f), true);
    float c7[7];
    dog.commandExt(1.0f, c7);
    CHECK_NEAR(c7[0], vx, 0.0);
    CHECK_NEAR(c7[3], crouch, 0.0);
    CHECK_NEAR(c7[4], -1.0f, 0.0);
    CHECK_NEAR(c7[5], 0.03f, 0.0);
    // stale -> the trained stand command (crouch back to 1.0)
    dog.commandExt(kStaleMs + 2.0f, c7);
    CHECK_NEAR(c7[0], 0.0f, 0.0);
    CHECK_NEAR(c7[3], 1.0f, 0.0);
    CHECK_NEAR(c7[4], 0.0f, 0.0);
    // ENABLE off zeroes the extras like vx/wz
    pkt.seq = 2;
    pkt.flags = 0;
    CHECK_EQ(dog.accept(pkt, kStaleMs + 3.0f), true);
    dog.commandExt(kStaleMs + 4.0f, c7);
    CHECK_NEAR(c7[4], 0.0f, 0.0);
    CHECK_NEAR(c7[3], 1.0f, 0.0);
}

void testBadFrames() {
    for (size_t i = 0; i < V::kNumBadCmd; ++i) {
        const auto& b = V::kBadCmd[i];
        Command out{};
        const Err e = decodeCommand(b.wire, b.len, out);
        ++testutil::g_checks;
        if (strcmp(errName(e), b.err) != 0) {
            char msg[128];
            snprintf(msg, sizeof msg, "bad frame %zu: got %s want %s", i,
                     errName(e), b.err);
            testutil::fail(__FILE__, __LINE__, msg);
        }
    }
}

void testEverySingleBitFlipIsCaught() {
    // tests/test_protocol.py:test_crc_catches_every_single_bit_flip, ported.
    uint8_t good[kCmdLen];
    encodeCommand(good, 3, 0.7f, -0.2f, kFlagEnable);
    int caught = 0, tried = 0;
    for (size_t byte = 0; byte + 2 < kCmdLen; ++byte) {
        for (int bit = 0; bit < 8; ++bit) {
            uint8_t bad[kCmdLen];
            memcpy(bad, good, kCmdLen);
            bad[byte] ^= static_cast<uint8_t>(1u << bit);
            Command out{};
            ++tried;
            if (decodeCommand(bad, kCmdLen, out) != Err::kOk) ++caught;
        }
    }
    CHECK_EQ(caught, tried);
    CHECK_EQ(tried, 96);
}

void testTelemetryFrames() {
    for (size_t i = 0; i < V::kNumTlm; ++i) {
        const auto& c = V::kTlm[i];
        Telemetry t{};
        t.seq_echo = c.seq;
        t.state = static_cast<LinkState>(c.state);
        t.vbat_v = c.vbat;
        t.up_z = c.up_z;
        t.vx_est = c.vx;
        t.wz_est = c.wz;
        t.servo_err = c.servo_err;
        t.loop_late_pct = c.late;
        t.t_us = c.t_us;
        uint8_t wire[kTlmLen];
        CHECK_EQ(encodeTelemetry(wire, t), kTlmLen);
        CHECK_BYTES(wire, c.wire, kTlmLen);

        Telemetry back{};
        CHECK_EQ(static_cast<int>(decodeTelemetry(c.wire, kTlmLen, back)),
                 static_cast<int>(Err::kOk));
        CHECK_EQ(back.seq_echo, c.seq);
        CHECK(back.t_us == c.t_us);
        CHECK_EQ(static_cast<int>(back.state), c.state);
        CHECK_EQ(back.servo_err, c.servo_err);
        CHECK_EQ(back.loop_late_pct, c.late);
        CHECK_NEAR(back.up_z, c.up_z, 1e-3);
        // seq_echo's low byte is the bench diagnostic in kBench frames and
        // nothing at all anywhere else. Python's Telemetry.diag froze the
        // expected value; this is the same rule, transcribed.
        CHECK_EQ(telemetryDiag(back), c.diag);
    }
    // Crossing the two sockets must not decode (both live on one host).
    uint8_t cmd[kCmdLen + 6] = {};
    encodeCommand(cmd, 1, 0.0f, 0.0f, 0);
    Telemetry out{};
    CHECK(decodeTelemetry(cmd, kTlmLen, out) != Err::kOk);
}

void checkReason(uint8_t diag, const char* want, size_t i) {
    const char* got = diagReason(diag);
    ++testutil::g_checks;
    if (strcmp(got, want) != 0) {
        char msg[512];
        snprintf(msg, sizeof msg,
                 "diag case %zu (0x%02X): got \"%s\" want \"%s\"", i, diag,
                 got, want);
        testutil::fail(__FILE__, __LINE__, msg);
    }
}

void testBenchDiagnostics() {
    // The whole point of this byte is that the operator reads its SENTENCE,
    // so the sentences are golden too -- two copies of a message drift the
    // moment one side is reworded.
    for (size_t i = 0; i < V::kNumDiag; ++i) {
        const auto& c = V::kDiag[i];
        const uint8_t packed = packDiag(c.run != 0, c.cal_ok != 0,
                                        static_cast<ArmResult>(c.result));
        CHECK_EQ(packed, c.packed);
        CHECK_EQ(static_cast<int>(diagArmResult(packed)), c.result);
        CHECK_EQ((packed & kDiagRun) != 0, c.run != 0);
        CHECK_EQ((packed & kDiagCalOk) != 0, c.cal_ok != 0);
        checkReason(packed, c.reason, i);
    }
    for (size_t i = 0; i < V::kNumDiagRaw; ++i) {
        const auto& c = V::kDiagRaw[i];
        checkReason(c.diag, c.reason, i);
        // Reserved bits 2-3 must not leak into the result nibble, and an
        // ArmResult this build has never heard of must stay unrecognised
        // rather than aliasing onto kNone/kAccepted/kRefusedNoCal.
        const int known =
            static_cast<int>(diagArmResult(c.diag)) <=
            static_cast<int>(ArmResult::kRefusedNoCal);
        CHECK_EQ(known, c.known);
    }
    // Boot state: nothing asked, nothing refused, nothing calibrated.
    CHECK_EQ(packDiag(false, false, ArmResult::kNone), 0);
}

// Issue #281: an operator stop that lands on the bench while a servo reset is
// slewing ends the reset with no readback. The beacon must stop saying
// HOME_PENDING (bench motion in progress), or a soft stop (HOLD) never
// confirms and the tools escalate it to a hard one. It reports the stop.
void testBenchStopEndsAReset() {
    const ArmResult cut = benchStopResult(ArmResult::kHomePending, true);
    CHECK_EQ(static_cast<int>(cut), static_cast<int>(ArmResult::kDisarmedStop));
    CHECK(!isHomeResult(cut));       // the reset is over, not pending or failed
    const char* why = diagReason(packDiag(false, true, cut));
    CHECK(strstr(why, "operator STOP") != nullptr);
    // A reset typed on the tether need not have put HOME_PENDING in the
    // beacon; the stop still ends it.
    CHECK_EQ(static_cast<int>(benchStopResult(ArmResult::kAccepted, true)),
             static_cast<int>(ArmResult::kDisarmedStop));
    // No reset under way: every verdict stands (a flail hold's reason, a
    // finished reset's, a refusal's).
    for (int r = 0; r <= static_cast<int>(ArmResult::kDisarmedStop); ++r) {
        const auto a = static_cast<ArmResult>(r);
        CHECK_EQ(static_cast<int>(benchStopResult(a, false)), r);
    }
}

// The command envelope: the generated header against the bands derived from
// the run's config.json (tools/gen_envelope.py writes both, so a hand edit of
// either fails here), then the clamp on both sides of every band against the
// Python reference run on the same envelope (envelope_vectors.h).
void testEnvelopeBands() {
    const auto& b = E::kBands;
    CHECK_NEAR(kVFwdMin, b.v_fwd_min, 0.0);
    CHECK_NEAR(kVFwdMax, b.v_fwd_max, 0.0);
    CHECK_NEAR(kVBackMin, b.v_back_min, 0.0);
    CHECK_NEAR(kVBackMax, b.v_back_max, 0.0);
    CHECK_NEAR(kVyMin, b.vy_min, 0.0);
    CHECK_NEAR(kVyMax, b.vy_max, 0.0);
    CHECK_NEAR(kWMax, b.w_max, 0.0);
    CHECK_NEAR(kCrouchMin, b.crouch_min, 0.0);
}

void testClampToEnvelope() {
    for (size_t i = 0; i < E::kNumClamp; ++i) {
        const auto& c = E::kClamp[i];
        float vx = 0.0f, wz = 0.0f;
        clampToEnvelope(c.vx, c.wz, vx, wz);
        CHECK_NEAR(vx, c.out_vx, 1e-6);
        CHECK_NEAR(wz, c.out_wz, 1e-6);
    }
    // The same property stated outright, from the header's own constants: the
    // hole under each minimum is a stand on BOTH sides, a turn survives it,
    // each band's edges pass through, and past a maximum is clamped.
    float vx = 1.0f, wz = 1.0f;
    if (kVFwdMin > 0.0f) {
        clampToEnvelope(kVFwdMin * 0.5f, 0.7f, vx, wz);
        CHECK_NEAR(vx, 0.0f, 0.0);
        CHECK_NEAR(wz, 0.7f, 0.0);
    }
    clampToEnvelope(kVFwdMin, 0.0f, vx, wz);
    CHECK_NEAR(vx, kVFwdMin, 0.0);
    clampToEnvelope(kVFwdMax + 1.0f, 0.0f, vx, wz);
    CHECK_NEAR(vx, kVFwdMax, 0.0);
    if (kVBackMin > 0.0f) {
        clampToEnvelope(-kVBackMin * 0.5f, 0.0f, vx, wz);
        CHECK_NEAR(vx, 0.0f, 0.0);
    }
    clampToEnvelope(-kVBackMin, 0.0f, vx, wz);
    CHECK_NEAR(vx, kVBackMax > 0.0f ? -kVBackMin : 0.0f, 0.0);
    clampToEnvelope(-kVBackMax - 1.0f, 0.0f, vx, wz);
    CHECK_NEAR(vx, -kVBackMax, 0.0);
    // backward does not borrow the forward band
    clampToEnvelope(-kVFwdMax - 1.0f, 0.0f, vx, wz);
    CHECK_NEAR(vx, -kVBackMax, 0.0);
}

void testClampExtToEnvelope() {
    for (size_t i = 0; i < E::kNumClampExt; ++i) {
        const auto& c = E::kClampExt[i];
        Command pkt{};
        pkt.vy = c.in[0];
        pkt.crouch = c.in[1];
        pkt.lift = c.in[2];
        pkt.foot_dx = c.in[3];
        pkt.foot_dz = c.in[4];
        clampExtToEnvelope(pkt);
        CHECK_NEAR(pkt.vy, c.out[0], 0.0);
        CHECK_NEAR(pkt.crouch, c.out[1], 0.0);
        CHECK_NEAR(pkt.lift, c.out[2], 0.0);
        CHECK_NEAR(pkt.foot_dx, c.out[3], 0.0);
        CHECK_NEAR(pkt.foot_dz, c.out[4], 0.0);
    }
    // lateral: the hole under kVyMin is a stand on both sides; both edges pass
    Command p{};
    for (float sgn : {1.0f, -1.0f}) {
        p.vy = sgn * kVyMin * 0.5f;
        clampExtToEnvelope(p);
        CHECK_NEAR(p.vy, 0.0f, 0.0);
        p.vy = sgn * kVyMin;
        clampExtToEnvelope(p);
        CHECK_NEAR(p.vy, sgn * kVyMin, 0.0);
        p.vy = sgn * (kVyMax + 1.0f);
        clampExtToEnvelope(p);
        CHECK_NEAR(p.vy, sgn * kVyMax, 0.0);
    }
}

// The volume clamp (#263): linkproto::clampToVolume bit for bit against sim/cmd_kernel.py
// volume_clamp on fixed axes (a literal table; tests/test_cmd_kernel.py keeps it equal to the
// Python law), with the deployed run's own ellipse checked from the generated vectors when the
// deployed run is volume-trained. No axes = no volume: unchanged.
constexpr float kVolGoldenAxes[3] = {0.239999995f, 0.400000006f, 0.25f};
// BEGIN VOLUME GOLDEN
constexpr float kVolGolden[][4] = {
    {0.239999995f, 0.25f, 0.169705614f, 0.176776692f},
    {0.239999995f, -0.25f, 0.169705614f, -0.176776692f},
    {-0.400000006f, 0.25f, -0.282842726f, 0.176776692f},
    {-0.400000006f, -0.25f, -0.282842726f, -0.176776692f},
    {0.100000001f, 0.100000001f, 0.100000001f, 0.100000001f},
    {-0.200000003f, 0.100000001f, -0.200000003f, 0.100000001f},
    {0.200000003f, 0.200000003f, 0.173132941f, 0.173132941f},
    {0.119999997f, 0.200000003f, 0.119999997f, 0.200000003f},
    {0.239999995f, 0.0f, 0.239999995f, 0.0f},
    {0.0f, 0.25f, 0.0f, 0.25f},
    {-0.400000006f, 0.0f, -0.400000006f, 0.0f},
    {0.0f, -0.25f, 0.0f, -0.25f},
    {0.0f, 0.0f, 0.0f, 0.0f},
    {0.0013f, 0.25f, 0.00129998091f, 0.249996334f},
    {0.239999995f, -0.00100000005f, 0.239998072f, -0.000999992015f},
    {-0.00999999978f, -0.248999998f, -0.00999999978f, -0.248999998f},
    {0.169705629f, 0.176776692f, 0.169705629f, 0.176776692f},
    {-0.300000012f, -0.200000003f, -0.273576468f, -0.182384297f},
};
// END VOLUME GOLDEN

uint32_t floatBits(float f) {
    uint32_t u = 0;
    memcpy(&u, &f, sizeof u);
    return u;
}
bool sameBits(float a, float b) { return floatBits(a) == floatBits(b); }

void testClampToVolume() {
    const VolumeAxes ax{kVolGoldenAxes[0], kVolGoldenAxes[1], kVolGoldenAxes[2]};
    int bad = 0;
    for (const auto& c : kVolGolden) {
        float vx = c[0], vy = c[1];
        clampToVolume(vx, vy, ax);
        if (!sameBits(vx, c[2]) || !sameBits(vy, c[3])) {
            ++bad;
            fprintf(stderr, "clampToVolume(%.9g, %.9g): got %.9g %.9g want %.9g %.9g\n", c[0],
                    c[1], vx, vy, c[2], c[3]);
        }
    }
    CHECK_EQ(bad, 0);
    // No volume (every non-volume run): the corner passes, as the per-axis bands left it.
    float vx = 0.24f, vy = 0.25f;
    clampToVolume(vx, vy, VolumeAxes{0.0f, 0.0f, 0.0f});
    CHECK(sameBits(vx, 0.24f) && sameBits(vy, 0.25f));
#ifdef LINKPROTO_CMD_VOLUME
    for (size_t i = 0; i < E::kNumClampVol; ++i) {
        const auto& c = E::kClampVol[i];
        float x = c.vx, y = c.vy;
        clampToVolume(x, y, kDeployedVolume);
        CHECK(sameBits(x, c.out_vx) && sameBits(y, c.out_vy));
    }
    // the Watchdog applies it: a full-stick corner reaches the loop on the ellipse
    Watchdog dog;
    Command pkt{};
    pkt.seq = 1;
    pkt.flags = kFlagEnable;
    pkt.vx = kVolFwd;
    pkt.vy = kVolLat;
    CHECK(dog.accept(pkt, 0.0f));
    float out[7];
    dog.commandExt(1.0f, out);
    const float nx = out[0] / kVolFwd, ny = out[1] / kVolLat;
    CHECK_NEAR(nx * nx + ny * ny, 1.0f, 1e-5);
#else
    CHECK(kDeployedVolume.fwd == 0.0f && kDeployedVolume.back == 0.0f &&
          kDeployedVolume.lat == 0.0f);
#endif
}

// The vectors' watchdog outputs were clamped to the deployed set's envelope.
// A policy profile trained on another (a get-up's) checks them only when its
// compiled envelope is that one; its own clamp is pinned by its set's
// cmd_envelope_vectors.h.
bool watchdogEnvelopeIsTheVectors() {
    const float compiled[5] = {kVFwdMin, kVFwdMax, kVBackMin, kVBackMax, kWMax};
    for (int i = 0; i < 5; ++i) {
        if (!sameBits(compiled[i], V::kWdEnvelope[i])) return false;
    }
    return sameBits(kDeployedVolume.fwd, V::kWdVolume[0]) &&
           sameBits(kDeployedVolume.back, V::kWdVolume[1]) &&
           sameBits(kDeployedVolume.lat, V::kWdVolume[2]);
}

void testWatchdog() {
    Watchdog dog;
    CHECK(dog.valid());
    CHECK(!Watchdog(500.0f, 100.0f).valid());    // 0 < stale < relax
    const bool outputs = watchdogEnvelopeIsTheVectors();
    if (!outputs) {
        printf("  watchdog: this set's envelope is not the deployed one: "
               "accept/state checked, outputs not\n");
    }

    for (size_t i = 0; i < V::kNumWatchdog; ++i) {
        const auto& s = V::kWatchdog[i];
        if (s.op == 0) {
            Command pkt{s.seq, s.vx, s.wz, s.flags};
            const bool ok = dog.accept(pkt, s.now_ms);
            CHECK_EQ(static_cast<int>(ok), s.accepted);
        } else if (s.op == 1) {
            const LinkState st = dog.state(s.now_ms);
            ++testutil::g_checks;
            if (strcmp(stateName(st), s.state) != 0) {
                char msg[160];
                snprintf(msg, sizeof msg,
                         "watchdog step %zu at %.1f ms: got %s want %s", i,
                         static_cast<double>(s.now_ms), stateName(st),
                         s.state);
                testutil::fail(__FILE__, __LINE__, msg);
            }
        } else if (outputs) {
            float vx = 0.0f, wz = 0.0f;
            dog.command(s.now_ms, vx, wz);
            CHECK_NEAR(vx, s.out_vx, 1e-6);
            CHECK_NEAR(wz, s.out_wz, 1e-6);
        }
        CHECK_EQ(dog.rejected(), s.rejected);
    }
}

void runArmScript(const V::ArmStep* steps, size_t n) {
    ArmLatch latch;
    for (size_t i = 0; i < n; ++i) {
        bool want = false;
        const bool edge = latch.update(steps[i].flags, want);
        const int verdict = edge ? static_cast<int>(want) : -1;
        ++testutil::g_checks;
        if (verdict != steps[i].verdict) {
            char msg[128];
            snprintf(msg, sizeof msg, "arm step %zu flags 0x%02X: got %d want %d",
                     i, steps[i].flags, verdict, steps[i].verdict);
            testutil::fail(__FILE__, __LINE__, msg);
        }
        CHECK(latch.haveLevel());
        CHECK_EQ(static_cast<int>(latch.level()),
                 static_cast<int>((steps[i].flags & kFlagArm) != 0));
    }
}

void testArmLatch() {
    ArmLatch fresh;
    CHECK(!fresh.haveLevel());
    runArmScript(V::kArm, V::kNumArm);
    runArmScript(V::kArmHeld, V::kNumArmHeld);
}

void testEndToEnd() {
    // docs/control-channel.md's port note 4, in miniature.
    Watchdog dog;
    uint8_t wire[kCmdLen];
    const float v = 0.5f * (kVFwdMin + kVFwdMax);   // inside the trained band
    encodeCommand(wire, 1, v, -0.5f, kFlagEnable);
    Command pkt{};
    CHECK_EQ(static_cast<int>(decodeCommand(wire, kCmdLen, pkt)),
             static_cast<int>(Err::kOk));
    CHECK(dog.accept(pkt, 0.0f));
    float vx = 0.0f, wz = 0.0f;
    dog.command(0.0f, vx, wz);
    CHECK_NEAR(vx, v, 1e-3);
    CHECK_NEAR(wz, -0.5, 1e-3);
}

void testDemux() {
    // The UART0 stream carries CLI lines and binary frames on one wire.
    Demux d;
    const char* line = "scan\n";
    Demux::Event ev = Demux::Event::kNone;
    for (const char* p = line; *p; ++p) ev = d.push(static_cast<uint8_t>(*p));
    CHECK_EQ(static_cast<int>(ev), static_cast<int>(Demux::Event::kLine));
    CHECK(strcmp(d.line(), "scan") == 0);

    uint8_t wire[kCmdLen];
    encodeCommand(wire, 12, 0.6f, 0.1f, kFlagEnable);
    ev = Demux::Event::kNone;
    for (size_t i = 0; i < kCmdLen; ++i) ev = d.push(wire[i]);
    CHECK_EQ(static_cast<int>(ev), static_cast<int>(Demux::Event::kFrame));
    Command pkt{};
    CHECK_EQ(static_cast<int>(decodeCommand(d.frame(), kCmdLen, pkt)),
             static_cast<int>(Err::kOk));
    CHECK_EQ(pkt.seq, 12);

    // A line that merely starts with 'B' is still a line.
    const char* b = "Bus\r\n";
    ev = Demux::Event::kNone;
    for (const char* p = b; *p; ++p) {
        const Demux::Event e = d.push(static_cast<uint8_t>(*p));
        if (e != Demux::Event::kNone) ev = e;
    }
    CHECK_EQ(static_cast<int>(ev), static_cast<int>(Demux::Event::kLine));
    CHECK(strcmp(d.line(), "Bus") == 0);

    // A frame arriving right after a line, with no separator, still parses.
    d.reset();
    for (const char* p = "volt\n"; *p; ++p) d.push(static_cast<uint8_t>(*p));
    ev = Demux::Event::kNone;
    for (size_t i = 0; i < kCmdLen; ++i) ev = d.push(wire[i]);
    CHECK_EQ(static_cast<int>(ev), static_cast<int>(Demux::Event::kFrame));

    // Overlong garbage does not run off the end of the buffer.
    d.reset();
    ev = Demux::Event::kNone;
    for (int i = 0; i < 400; ++i) ev = d.push('x');
    CHECK(ev == Demux::Event::kOverflow || ev == Demux::Event::kNone);
}

// Feeds `n` bytes; returns the last event that was not kNone and how many
// kFrame events there were.
Demux::Event feed(Demux& d, const uint8_t* p, size_t n, int* frames = nullptr) {
    Demux::Event last = Demux::Event::kNone;
    for (size_t i = 0; i < n; ++i) {
        const Demux::Event e = d.push(p[i]);
        if (e == Demux::Event::kFrame && frames != nullptr) ++*frames;
        if (e != Demux::Event::kNone) last = e;
    }
    return last;
}

// A 24 B frame whose 14 B prefix does not decode on its own (the sender's
// rule, extFrameSplits): from `seq` up.
uint32_t encodeUnsplit(uint8_t* wire, Command c) {
    for (;; ++c.seq) {
        CHECK_EQ(encodeCommandExt(wire, c), kCmdLenExt);
        if (!extFrameSplits(wire)) return c.seq;
    }
}

void testDemuxExtended() {
    // issue #395: UART0 takes the 24 B frame the radio takes, beside the 14 B
    // one and CLI lines, with nothing between them.
    Command c{};
    c.seq = 40;
    c.vx = 0.2f;
    c.wz = -0.3f;
    c.flags = kFlagEnable | kFlagArm | kFlagPose | kFlagAtt | kFlagPwr;
    c.vy = 0.05f;
    c.crouch = 0.8f;
    c.lift = 1.0f;
    c.foot_dx = 0.01f;
    c.foot_dz = 0.02f;
    uint8_t ext[kCmdLenExt];
    const uint32_t seq = encodeUnsplit(ext, c);
    uint8_t classic[kCmdLen];
    encodeCommand(classic, 77, 0.4f, 0.0f, kFlagEnable | kFlagArm);

    Demux d;
    int frames = 0;
    CHECK_EQ(static_cast<int>(feed(d, ext, sizeof ext, &frames)),
             static_cast<int>(Demux::Event::kFrame));
    CHECK_EQ(frames, 1);
    CHECK_EQ(d.frameLen(), kCmdLenExt);
    Command got{};
    CHECK_EQ(static_cast<int>(decodeCommand(d.frame(), d.frameLen(), got)),
             static_cast<int>(Err::kOk));
    CHECK_EQ(got.seq, seq);
    CHECK_NEAR(got.vy, 0.05f, 1e-3);
    CHECK_NEAR(got.crouch, 0.8f, 1e-3);
    CHECK_NEAR(got.foot_dz, 0.02f, 1e-3);
    CHECK(got.pose() && got.att() && got.pwr());

    // ... then a 14 B frame straight after it: still 14 B.
    frames = 0;
    CHECK_EQ(static_cast<int>(feed(d, classic, sizeof classic, &frames)),
             static_cast<int>(Demux::Event::kFrame));
    CHECK_EQ(frames, 1);
    CHECK_EQ(d.frameLen(), kCmdLen);
    CHECK_EQ(static_cast<int>(decodeCommand(d.frame(), d.frameLen(), got)),
             static_cast<int>(Err::kOk));
    CHECK_EQ(got.seq, 77u);

    // A line, a 24 B frame, a line, with the newline before each frame a
    // stream sender puts there: every one comes out whole.
    d.reset();
    const char* l1 = "stat\n";
    CHECK_EQ(static_cast<int>(feed(d, reinterpret_cast<const uint8_t*>(l1),
                                   strlen(l1))),
             static_cast<int>(Demux::Event::kLine));
    CHECK(strcmp(d.line(), "stat") == 0);
    const uint8_t nl = '\n';
    CHECK_EQ(static_cast<int>(feed(d, &nl, 1)), static_cast<int>(Demux::Event::kNone));
    frames = 0;
    feed(d, ext, sizeof ext, &frames);
    CHECK_EQ(frames, 1);
    CHECK_EQ(d.frameLen(), kCmdLenExt);
    const char* l2 = "volt\r\n";
    CHECK_EQ(static_cast<int>(feed(d, reinterpret_cast<const uint8_t*>(l2),
                                   strlen(l2))),
             static_cast<int>(Demux::Event::kLine));
    CHECK(strcmp(d.line(), "volt") == 0);

    // A corrupted 24 B frame: one kFrame of 24 bytes that does not decode
    // (the link task counts it bad and drops it), and the stream goes on.
    uint8_t bad[kCmdLenExt];
    memcpy(bad, ext, sizeof bad);
    bad[15] ^= 0x40;
    d.reset();
    frames = 0;
    feed(d, bad, sizeof bad, &frames);
    CHECK_EQ(frames, 1);
    CHECK_EQ(d.frameLen(), kCmdLenExt);
    CHECK(decodeCommand(d.frame(), d.frameLen(), got) != Err::kOk);
    frames = 0;
    feed(d, &nl, 1);
    feed(d, classic, sizeof classic, &frames);
    CHECK_EQ(frames, 1);
    CHECK_EQ(d.frameLen(), kCmdLen);

    // The rule the sender keeps: a 24 B frame whose 14 B prefix decodes is cut
    // at 14 by the stream, so a stream sender never sends one. Find such a
    // frame by seq (about 1 in 65536) and show both halves of the rule.
    Command s = c;
    uint8_t split[kCmdLenExt];
    bool found = false;
    for (uint32_t q = 0; q < 2000000u && !found; ++q) {
        s.seq = q;
        encodeCommandExt(split, s);
        found = extFrameSplits(split);
    }
    CHECK(found);
    d.reset();
    frames = 0;
    for (size_t i = 0; i < kCmdLen; ++i) {
        if (d.push(split[i]) == Demux::Event::kFrame) ++frames;
    }
    CHECK_EQ(frames, 1);
    CHECK_EQ(d.frameLen(), kCmdLen);
    uint8_t fixed[kCmdLenExt];
    CHECK(encodeUnsplit(fixed, s) > s.seq);   // a later seq that does not split
    CHECK(!extFrameSplits(fixed));
}

void testTetherCommander() {
    // issue #395: a tether with no commander stays as it was -- the classic
    // beacon while the loop runs, nothing benched, no blocks.
    TetherCommander t;
    CHECK(!t.present());
    CHECK(TetherCommander::classicBeacon(t.present(), true));
    CHECK(!TetherCommander::classicBeacon(t.present(), false));
    CHECK(!t.ask().pose && !t.ask().att && !t.ask().pwr);

    // The first valid frame makes a commander: from then on its beacon is the
    // tether's only one, in every mode, with what its LAST frame asked for.
    Command c{};
    c.flags = kFlagPose | kFlagPwr;
    t.onFrame(c);
    CHECK(t.present());
    CHECK(!TetherCommander::classicBeacon(t.present(), true));
    CHECK(!TetherCommander::classicBeacon(t.present(), false));
    CHECK(t.ask().pose && !t.ask().att && t.ask().pwr);
    c.flags = kFlagAtt;              // levels, replaced together
    t.onFrame(c);
    CHECK(!t.ask().pose && t.ask().att && !t.ask().pwr);
    c.flags = kFlagStop | kFlagEstop; // an operator stop is a frame too
    t.onFrame(c);
    CHECK(t.present());
    CHECK(!t.ask().pose && !t.ask().att && !t.ask().pwr);
}

}  // namespace

// Extended telemetry (mirror mode): the classic body plus 10 joint angles,
// diffed against the bytes link/protocol.py produced. The frame is REQUESTED
// with kFlagPose and never volunteered -- see docs/mirror-mode.md for why
// telemetry could not copy the command frame's length-selection trick.
void testExtendedTelemetryFrames() {
    for (size_t c = 0; c < V::kNumTlmExt; ++c) {
        const V::TlmExtCase& k = V::kTlmExt[c];
        Telemetry t{};
        t.seq_echo = k.seq;
        t.state = static_cast<LinkState>(k.state);
        t.vbat_v = k.vbat;
        t.up_z = k.up_z;
        t.vx_est = k.vx;
        t.wz_est = k.wz;
        t.servo_err = k.servo_err;
        t.loop_late_pct = k.late;
        t.n_joints = static_cast<uint8_t>(kNumJoints);
        for (size_t i = 0; i < kNumJoints; ++i) t.joints[i] = k.joints[i];
        t.t_us = k.t_us;

        uint8_t wire[kTlmLenExt];
        const size_t n = encodeTelemetry(wire, t);
        CHECK_EQ(n, kTlmLenExt);
        CHECK_BYTES(wire, k.wire, kTlmLenExt);

        Telemetry back{};
        CHECK(decodeTelemetry(k.wire, kTlmLenExt, back) == Err::kOk);
        CHECK_EQ(back.n_joints, kNumJoints);
        CHECK(back.t_us == k.t_us);
        for (size_t i = 0; i < kNumJoints; ++i) {
            // Milli-radian quantisation, and the saturating cases clamp.
            const float want = k.joints[i] > 32.767f    ? 32.767f
                             : k.joints[i] < -32.768f   ? -32.768f
                                                        : k.joints[i];
            CHECK_NEAR(back.joints[i], want, 0.001f);
        }
    }
}

// The property every existing commander depends on: not asking changes
// nothing. A Telemetry with no joints must encode to the classic 28 B frame,
// byte for byte, and a classic frame must decode with no joints.
void testClassicTelemetryIsUntouched() {
    for (size_t c = 0; c < V::kNumTlm; ++c) {
        const V::TlmCase& k = V::kTlm[c];
        Telemetry t{};
        t.seq_echo = k.seq;
        t.state = static_cast<LinkState>(k.state);
        t.vbat_v = k.vbat;
        t.up_z = k.up_z;
        t.vx_est = k.vx;
        t.wz_est = k.wz;
        t.servo_err = k.servo_err;
        t.loop_late_pct = k.late;
        t.t_us = k.t_us;
        t.n_joints = 0;                       // did not ask
        uint8_t wire[kTlmLenExt];
        CHECK_EQ(encodeTelemetry(wire, t), kTlmLen);
        CHECK_BYTES(wire, k.wire, kTlmLen);

        Telemetry back{};
        CHECK(decodeTelemetry(k.wire, kTlmLen, back) == Err::kOk);
        CHECK_EQ(back.n_joints, 0);
    }
    // Every length that is none of the eight is refused -- including the
    // ones a truncated or padded frame of each kind would produce, and the
    // version-1 lengths (28 B classic, 48 B with ten joints).
    Telemetry junk{};
    uint8_t buf[kTlmLenMax + 1] = {0};
    const size_t bad[] = {0,  20, 28, 40, 48, kTlmLen - 1, kTlmLen + 1,
                          kTlmLenAtt + 1, kTlmLenExt - 1, kTlmLenExt + 1,
                          kTlmLenExtAtt + 1, kTlmLenPwr - 1, kTlmLenPwr + 1,
                          kTlmLenAttPwr + 1, kTlmLenExtPwr - 1, kTlmLenExtPwr + 1,
                          kTlmLenExtAttPwr - 1, kTlmLenExtAttPwr + 1};
    for (size_t n : bad) {
        CHECK(decodeTelemetry(buf, n, junk) == Err::kBadLength);
    }
}

// Timestamps: the u64 is carried byte-exact (the vectors above already diffed
// every byte, including 2^64-1 and the real-clock value), and the CRC covers
// it: flip one bit of it and the frame is refused.
void testTimestampIsInsideTheCrc() {
    uint8_t wire[kTlmLen];
    memcpy(wire, V::kTlm[1].wire, kTlmLen);
    wire[kTlmTimeOff + 3] ^= 0x10;
    Telemetry junk{};
    CHECK(decodeTelemetry(wire, kTlmLen, junk) == Err::kBadCrc);
}

// Protocol version 2 (issue #81): a version-1 frame is refused outright, in
// both directions, rather than half-read -- a v1 beacon's servo_err byte and
// joint block mean something else. The v1 command frame is one of the
// generated bad-command cases; this is the telemetry side: a well-formed v2
// frame with only the version byte (and so its CRC) set back to 1.
void testVersionOneTelemetryIsRefused() {
    uint8_t wire[kTlmLen];
    memcpy(wire, V::kTlm[1].wire, kTlmLen);
    wire[2] = 1;
    const uint16_t crc = crc16Ccitt(wire, kTlmLen - 2);
    wire[kTlmLen - 2] = static_cast<uint8_t>(crc & 0xFF);
    wire[kTlmLen - 1] = static_cast<uint8_t>(crc >> 8);
    Telemetry junk{};
    CHECK(decodeTelemetry(wire, kTlmLen, junk) == Err::kBadVersion);
    CHECK_EQ(kVersion, 2);
    CHECK_EQ(kNumJoints, 17u);
    CHECK_EQ(kTlmLen, 31u);
    CHECK_EQ(kTlmLenExt, 65u);
}

// kFlagPose is a level on the wire and must not disturb the other three.
void testPoseFlag() {
    uint8_t wire[kCmdLen];
    encodeCommand(wire, 1, 0.0f, 0.0f,
                  static_cast<uint8_t>(kFlagArm | kFlagPose));
    Command c{};
    CHECK(decodeCommand(wire, kCmdLen, c) == Err::kOk);
    CHECK(c.pose());
    CHECK(c.arm());
    CHECK(!c.enabled());
    CHECK(!c.estop());

    encodeCommand(wire, 2, 0.0f, 0.0f, kFlagArm);
    CHECK(decodeCommand(wire, kCmdLen, c) == Err::kOk);
    CHECK(!c.pose());
}

// kFlagHome is the "reset the servos" request: a bit that must ride
// alongside every other flag without disturbing one, because the states it
// is FOR are the states the other bits are describing (E-stopped, benched).
void testHomeFlag() {
    uint8_t wire[kCmdLen];
    encodeCommand(wire, 1, 0.0f, 0.0f,
                  static_cast<uint8_t>(kFlagEstop | kFlagHome | kFlagPose));
    Command c{};
    CHECK(decodeCommand(wire, kCmdLen, c) == Err::kOk);
    CHECK(c.home());
    CHECK(c.estop());
    CHECK(c.pose());
    CHECK(!c.arm());
    CHECK(!c.enabled());

    encodeCommand(wire, 2, 0.0f, 0.0f, kFlagEstop);
    CHECK(decodeCommand(wire, kCmdLen, c) == Err::kOk);
    CHECK(!c.home());
}

// The edge rule, which is the whole safety argument for a bit that MOVES a
// robot from a standstill.
void testHomeLatch() {
    HomeLatch h;
    // A client that boots with the bit already set moves nothing: same
    // first-frame rule as ArmLatch, and here it matters more -- the request
    // re-poses ten joints, and nobody is necessarily watching.
    CHECK(!h.update(kFlagHome));
    CHECK(!h.update(kFlagHome));

    HomeLatch g;
    CHECK(!g.update(0));                       // first frame: level low, seen
    CHECK(g.update(kFlagHome));                // 0 -> 1: the one event
    CHECK(!g.update(kFlagHome));               // held: idempotent, no re-home
    CHECK(!g.update(kFlagHome));
    CHECK(!g.update(0));                       // 1 -> 0 is not an "un-home"
    CHECK(g.update(kFlagHome));                // ... and the next press works

    // Deaf to every other bit: an arm, an e-stop and a pose request in the
    // same frames must not fake an edge.
    HomeLatch q;
    CHECK(!q.update(kFlagArm));
    CHECK(!q.update(static_cast<uint8_t>(kFlagArm | kFlagEnable)));
    CHECK(!q.update(static_cast<uint8_t>(kFlagEstop | kFlagPose)));
    CHECK(q.update(static_cast<uint8_t>(kFlagEstop | kFlagHome)));
}

// -- the attitude block (2026-09-03) ----------------------------------------
// up_z alone is how FAR from upright, never which way. All four lengths must
// round-trip, and -- the part that actually matters -- adding the block must
// not have changed a single byte of the two frames that existed before it,
// because the robot is the SENDER and an unexpected length is a dropped frame
// at every client already built.
void testAttitudeIsAdditive() {
    Telemetry t = {};
    t.state = LinkState::kLive;
    t.seq_echo = 4242;
    t.vbat_v = 11.4f;
    t.up_z = 0.887f;
    t.vx_est = 0.4f;
    t.wz_est = -0.25f;
    t.loop_late_pct = 3;

    uint8_t plain[kTlmLenMax] = {0};
    const size_t n_plain = encodeTelemetry(plain, t);
    CHECK(n_plain == kTlmLen);

    // Same telemetry, now asking for attitude: 4 bytes longer, and the body
    // and stamp IDENTICAL. Only the CRC moves.
    t.have_att = 1;
    t.up_x = 0.450f;
    t.up_y = -0.100f;
    uint8_t att[kTlmLenMax] = {0};
    const size_t n_att = encodeTelemetry(att, t);
    CHECK(n_att == kTlmLenAtt);
    CHECK(memcmp(plain, att, kTlmLen - 2) == 0);

    Telemetry got = {};
    CHECK(decodeTelemetry(att, n_att, got) == Err::kOk);
    CHECK(got.have_att == 1);
    CHECK_NEAR(got.up_x, 0.450, 1e-3);
    CHECK_NEAR(got.up_y, -0.100, 1e-3);
    CHECK_NEAR(got.up_z, 0.887, 1e-3);
    CHECK(got.n_joints == 0);

    // With joints as well: the longest frame, joints BEFORE attitude, and the
    // joints-only frame's prefix still byte-identical.
    for (size_t i = 0; i < kNumJoints; ++i) {
        t.joints[i] = 0.1f * static_cast<float>(i) - 0.4f;
    }
    t.n_joints = static_cast<uint8_t>(kNumJoints);
    uint8_t both[kTlmLenMax] = {0};
    const size_t n_both = encodeTelemetry(both, t);
    CHECK(n_both == kTlmLenExtAtt);

    t.have_att = 0;
    uint8_t pose_only[kTlmLenMax] = {0};
    const size_t n_pose = encodeTelemetry(pose_only, t);
    CHECK(n_pose == kTlmLenExt);
    CHECK(memcmp(pose_only, both, kTlmLenExt - 2) == 0);   // all but the CRC

    Telemetry g2 = {};
    CHECK(decodeTelemetry(both, n_both, g2) == Err::kOk);
    CHECK(g2.n_joints == static_cast<uint8_t>(kNumJoints));
    CHECK(g2.have_att == 1);
    CHECK_NEAR(g2.up_x, 0.450, 1e-3);
    CHECK_NEAR(g2.up_y, -0.100, 1e-3);
    for (size_t i = 0; i < kNumJoints; ++i) {
        CHECK_NEAR(g2.joints[i], 0.1 * static_cast<double>(i) - 0.4, 1e-3);
    }

    // A frame that was not asked for attitude must report NONE, not zeros
    // that read as "perfectly upright".
    Telemetry g3 = {};
    CHECK(decodeTelemetry(plain, n_plain, g3) == Err::kOk);
    CHECK(g3.have_att == 0);

    // Lengths between the valid ones are still refused.
    Telemetry g4 = {};
    CHECK(decodeTelemetry(att, kTlmLenAtt - 1, g4) == Err::kBadLength);
    CHECK(decodeTelemetry(both, 42, g4) == Err::kBadLength);

    // A flipped bit in the new block must fail the CRC -- the block rides
    // inside it precisely because the CRC is length-agnostic.
    uint8_t bad[kTlmLenMax];
    memcpy(bad, both, n_both);
    bad[kTlmLenExt] = static_cast<uint8_t>(bad[kTlmLenExt] ^ 0x01);
    CHECK(decodeTelemetry(bad, n_both, g4) == Err::kBadCrc);
}

// The two implementations pinned to the SAME literal, so neither can drift
// onto its own private idea of the frame. Produced by link/protocol.py and
// asserted identically in tests/test_protocol.py -- this is the house rule
// that the port is diffed against a number, not against whatever Python said.
void testAttitudeFrameMatchesPython() {
    Telemetry t = {};
    t.state = LinkState::kLive;
    t.seq_echo = 4242;
    // 11.5 exactly, not 11.4: the encoder TRUNCATES millivolts to match
    // protocol.py, and 11.4f is 11.39999961 as a float, so it would truncate
    // to 11399 here and 11400 there -- a difference in the vbat field, not in
    // anything this test is about. (On the wire vbat is always an integer
    // millivolt from vbat_dv * 100, so the robot never hits this.)
    t.vbat_v = 11.5f;
    t.up_z = 0.887f;
    t.vx_est = 0.4f;
    t.wz_est = -0.25f;
    t.loop_late_pct = 3;
    t.have_att = 1;
    t.up_x = 0.450f;
    t.up_y = -0.100f;
    // Pinned to link/protocol.py's encoder, version 2: the u32 servo_err at
    // 16, loop_late_pct at 20, the u64 t_us (zero here -- never synced) at
    // 21, THEN the att block, then the CRC. Same literal as
    // tests/test_protocol.py asserts; re-pin both when the layout changes.
    const uint8_t want[] = {
        0x42, 0x54, 0x02, 0x00, 0x92, 0x10, 0x00, 0x00, 0xEC, 0x2C, 0x77, 0x03,
        0x90, 0x01, 0x06, 0xFF, 0x00, 0x00, 0x00, 0x00, 0x03, 0x00, 0x00, 0x00,
        0x00, 0x00, 0x00, 0x00, 0x00, 0xC2, 0x01, 0x9C, 0xFF, 0x04, 0x4D
    };
    uint8_t got[kTlmLenMax] = {0};
    const size_t n = encodeTelemetry(got, t);
    CHECK(n == sizeof want);
    for (size_t i = 0; i < sizeof want; ++i) CHECK(got[i] == want[i]);
}

// kFlagAtt is a request, like kFlagPose: its own bit, disturbing no other.
void testAttFlagIsItsOwnBit() {
    uint8_t wire[kCmdLen];
    Command c = {};
    encodeCommand(wire, 1, 0.0f, 0.0f, kFlagAtt);
    CHECK(decodeCommand(wire, kCmdLen, c) == Err::kOk);
    CHECK(c.att());
    CHECK(!c.pose() && !c.arm() && !c.estop() && !c.enabled() && !c.home());

    Command c2 = {};
    encodeCommand(wire, 2, 0.0f, 0.0f,
                  static_cast<uint8_t>(kFlagPose | kFlagAtt));
    CHECK(decodeCommand(wire, kCmdLen, c2) == Err::kOk);
    CHECK(c2.att() && c2.pose());
}

// -- the power block (issue #109) ---------------------------------------------
// Every +pwr length against protocol.py's bytes (vectors/protocol_vectors.h
// kTlmPwr), both ways.
void testPowerBlockVectors() {
    CHECK_EQ(V::kNumTlmPwr, 5u);
    for (size_t c = 0; c < V::kNumTlmPwr; ++c) {
        const V::TlmPwrCase& k = V::kTlmPwr[c];
        Telemetry t{};
        t.seq_echo = k.seq;
        t.state = static_cast<LinkState>(k.state);
        t.vbat_v = k.vbat;
        t.up_z = k.up_z;
        t.vx_est = k.vx;
        t.wz_est = k.wz;
        t.servo_err = k.servo_err;
        t.loop_late_pct = k.late;
        t.t_us = k.t_us;
        t.n_joints = k.n_joints;
        for (size_t i = 0; i < kNumJoints; ++i) t.joints[i] = k.joints[i];
        t.have_att = k.have_att;
        t.up_x = k.up_x;
        t.up_y = k.up_y;
        t.have_pwr = 1;
        t.pack_mv = k.pack_mv;
        t.batt = k.batt;
        t.pwr_flags = k.flags;
        t.rail_mv = k.rail_mv;
        uint8_t wire[kTlmLenMax] = {0};
        CHECK_EQ(encodeTelemetry(wire, t), k.len);
        CHECK_BYTES(wire, k.wire, k.len);

        Telemetry back{};
        CHECK(decodeTelemetry(k.wire, k.len, back) == Err::kOk);
        CHECK_EQ(back.have_pwr, 1);
        CHECK_EQ(back.pack_mv, k.pack_mv);
        CHECK_EQ(back.batt, k.batt);
        CHECK_EQ(back.pwr_flags, k.flags);
        CHECK_EQ(back.rail_mv, k.rail_mv);
        CHECK_EQ(back.n_joints, k.n_joints);
        CHECK_EQ(back.have_att, k.have_att);
        CHECK_EQ(back.t_us, k.t_us);
    }
}

// Adding the block changes no byte of the frame it extends; a frame nobody
// asked for power reports none; a flipped bit in the block fails the CRC.
void testPowerIsAdditive() {
    Telemetry t = {};
    t.state = LinkState::kBench;
    t.seq_echo = 7;
    t.vbat_v = 0.0f;
    t.up_z = 1.0f;
    t.have_att = 1;
    t.up_x = 0.1f;
    t.up_y = -0.1f;
    uint8_t att[kTlmLenMax] = {0};
    const size_t n_att = encodeTelemetry(att, t);
    CHECK_EQ(n_att, kTlmLenAtt);

    t.have_pwr = 1;
    t.pack_mv = 11840;
    t.batt = 1;
    t.pwr_flags = kPwrLite | kPwrEstop;
    t.rail_mv = 0;
    uint8_t both[kTlmLenMax] = {0};
    const size_t n_both = encodeTelemetry(both, t);
    CHECK_EQ(n_both, kTlmLenAttPwr);
    CHECK(memcmp(att, both, kTlmLenAtt - 2) == 0);   // all but the CRC

    Telemetry g = {};
    CHECK(decodeTelemetry(att, n_att, g) == Err::kOk);
    CHECK_EQ(g.have_pwr, 0);
    CHECK_EQ(g.pack_mv, 0);
    Telemetry g2 = {};
    CHECK(decodeTelemetry(both, n_both, g2) == Err::kOk);
    CHECK_EQ(g2.have_pwr, 1);
    CHECK_EQ(g2.have_att, 1);
    CHECK_NEAR(g2.up_x, 0.1, 1e-3);
    CHECK_EQ(g2.pack_mv, 11840);
    CHECK_EQ(g2.pwr_flags, kPwrLite | kPwrEstop);

    uint8_t bad[kTlmLenMax];
    memcpy(bad, both, n_both);
    bad[kTlmLenAtt - 2] = static_cast<uint8_t>(bad[kTlmLenAtt - 2] ^ 0x01);
    CHECK(decodeTelemetry(bad, n_both, g2) == Err::kBadCrc);
    // The eight lengths are distinct, and the longest is the buffer size.
    const size_t lens[] = {kTlmLen, kTlmLenAtt, kTlmLenExt, kTlmLenExtAtt,
                           kTlmLenPwr, kTlmLenAttPwr, kTlmLenExtPwr, kTlmLenExtAttPwr};
    for (size_t i = 0; i < 8; ++i) {
        for (size_t j = i + 1; j < 8; ++j) CHECK(lens[i] != lens[j]);
        CHECK(lens[i] <= kTlmLenMax);
    }
    CHECK_EQ(kTlmLenMax, 75u);
}

// Pinned to the literal tests/test_protocol.py asserts: the base frame, the
// stamp, then the power block (pack 11.84 V, warn, lite + E-stop + rail
// valid, RAIL_V 0.212 V), then the CRC.
void testPowerFrameMatchesPython() {
    Telemetry t = {};
    t.state = LinkState::kBench;
    t.seq_echo = 0x31;
    t.vbat_v = 0.0f;
    t.up_z = 1.0f;
    t.have_pwr = 1;
    t.pack_mv = 11840;
    t.batt = 1;
    t.pwr_flags = kPwrLite | kPwrEstop | kPwrRailValid;
    t.rail_mv = 212;
    const uint8_t want[] = {
        0x42, 0x54, 0x02, 0x07, 0x31, 0x00, 0x00, 0x00, 0x00, 0x00, 0xE8, 0x03,
        0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
        0x00, 0x00, 0x00, 0x00, 0x00, 0x40, 0x2E, 0x01, 0x15, 0xD4, 0x00,
        0xE7, 0x85
    };
    uint8_t got[kTlmLenMax] = {0};
    const size_t n = encodeTelemetry(got, t);
    CHECK(n == sizeof want);
    for (size_t i = 0; i < sizeof want; ++i) CHECK(got[i] == want[i]);
}

// kFlagPwr is a request like kFlagPose and kFlagAtt: its own bit.
void testPwrFlagIsItsOwnBit() {
    uint8_t wire[kCmdLen];
    Command c = {};
    encodeCommand(wire, 1, 0.0f, 0.0f, kFlagPwr);
    CHECK(decodeCommand(wire, kCmdLen, c) == Err::kOk);
    CHECK(c.pwr());
    CHECK(!c.pose() && !c.att() && !c.arm() && !c.estop() && !c.enabled() &&
          !c.home() && !c.stop());
    CHECK_EQ(kFlagPwr, 0x80);
}

// The leg odometry's frame (#88), against Python's bytes.
void testLegPoseVectors() {
    for (size_t i = 0; i < V::kNumLegPose; ++i) {
        const V::LegPoseCase& k = V::kLegPose[i];
        LegPose p;
        p.valid = k.valid;
        p.epoch = k.epoch;
        p.t_us = k.t_us;
        p.age_ms = k.age_ms;
        p.x = k.x;
        p.y = k.y;
        p.yaw = k.yaw;
        uint8_t wire[kLegPoseLen] = {0};
        CHECK_EQ(encodeLegPose(wire, p), kLegPoseLen);
        CHECK(memcmp(wire, k.wire, kLegPoseLen) == 0);
        LegPose back;
        CHECK(decodeLegPose(k.wire, kLegPoseLen, back) == Err::kOk);
        CHECK(back.valid == k.valid && back.epoch == k.epoch && back.t_us == k.t_us && back.age_ms == k.age_ms);
        if (!k.valid) {
            CHECK(isnan(back.x) && isnan(back.y) && isnan(back.yaw));
        } else if (fabsf(k.x) < 2000.0f) {
            CHECK_NEAR(back.x, k.x, 1e-6);
            CHECK_NEAR(back.y, k.y, 1e-6);
            CHECK_NEAR(back.yaw, k.yaw, 1e-6);
        }
    }
}

// Neither decoder takes the other's frame, which is what keeps an old console and a new board together;
// a damaged frame is refused; a pose that is no number goes out as no pose.
void testLegPoseIsItsOwnFrame() {
    LegPose p;
    p.valid = true;
    p.epoch = 5;
    p.x = 0.5f;
    p.y = -0.25f;
    p.yaw = 1.0f;
    uint8_t wire[kLegPoseLen + 1] = {0};
    encodeLegPose(wire, p);
    Telemetry t;
    CHECK(decodeTelemetry(wire, kLegPoseLen, t) == Err::kBadLength);
    LegPose back;
    for (size_t bit = 0; bit < 8 * kLegPoseLen; ++bit) {
        wire[bit / 8] = static_cast<uint8_t>(wire[bit / 8] ^ (1u << (bit % 8)));
        CHECK(decodeLegPose(wire, kLegPoseLen, back) != Err::kOk);
        wire[bit / 8] = static_cast<uint8_t>(wire[bit / 8] ^ (1u << (bit % 8)));
    }
    CHECK(decodeLegPose(wire, kLegPoseLen - 1, back) == Err::kBadLength);
    CHECK(decodeLegPose(wire, kLegPoseLen + 1, back) == Err::kBadLength);
    CHECK(!back.valid);                         // a refused frame leaves the caller's value alone
    uint8_t tlm[kTlmLenMax];
    const size_t n = encodeTelemetry(tlm, t);
    CHECK(decodeLegPose(tlm, n, back) != Err::kOk);

    // a flag bit from a newer board is ignored
    wire[3] = static_cast<uint8_t>(wire[3] | 0x80u);
    const uint16_t crc = crc16Ccitt(wire, kLegPoseLen - 2);
    wire[kLegPoseLen - 2] = static_cast<uint8_t>(crc & 0xFFu);
    wire[kLegPoseLen - 1] = static_cast<uint8_t>(crc >> 8);
    CHECK(decodeLegPose(wire, kLegPoseLen, back) == Err::kOk);
    CHECK(back.valid && back.x == 0.5f && back.y == -0.25f && back.yaw == 1.0f);

    p.y = NAN;
    encodeLegPose(wire, p);
    CHECK(decodeLegPose(wire, kLegPoseLen, back) == Err::kOk);
    CHECK(!back.valid && back.epoch == 5 && isnan(back.x));
}

int main() {
    testLegPoseVectors();
    testLegPoseIsItsOwnFrame();
    testPowerBlockVectors();
    testPowerIsAdditive();
    testPowerFrameMatchesPython();
    testPwrFlagIsItsOwnBit();
    testAttitudeIsAdditive();
    testAttitudeFrameMatchesPython();
    testAttFlagIsItsOwnBit();
    testCrc();
    testCommandFrames();
    testExtendedCommandFrames();
    testWatchdogExtChannels();
    testBadFrames();
    testEverySingleBitFlipIsCaught();
    testTelemetryFrames();
    testExtendedTelemetryFrames();
    testClassicTelemetryIsUntouched();
    testTimestampIsInsideTheCrc();
    testVersionOneTelemetryIsRefused();
    testPoseFlag();
    testHomeFlag();
    testHomeLatch();
    testBenchDiagnostics();
    testBenchStopEndsAReset();
    testEnvelopeBands();
    testClampToEnvelope();
    testClampExtToEnvelope();
    testClampToVolume();
    testWatchdog();
    testArmLatch();
    testEndToEnd();
    testDemux();
    testDemuxExtended();
    testTetherCommander();
    return testutil::report("protocol");
}
