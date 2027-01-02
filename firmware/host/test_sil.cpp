// The SIL library's C boundary, end to end (docs/sil-harness.md pyramid 1).
//
// What is actually at stake here, in the order the tests appear:
//   * the calibration map survives a round trip through the encoder's 4096
//     quantisation under a NOMINAL and a PERTURBED calibration -- a wrong
//     zero or a flipped dir is the classic bring-up failure;
//   * the kServoId permutation is applied on BOTH sides of the boundary. It
//     is not the identity, so the test asserts an identity mapping would
//     give a different answer;
//   * the exported-weight reader agrees, float for float, with an
//     independently written forward pass -- byte order, row-major kernels,
//     swish, the 2*act_dim head and the tanh mode;
//   * one tick with zeroed sensors produces the documented obs layout and
//     finite outputs.
#include <math.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include <string>
#include <vector>

#include "getup/deployed.h"
#include "obs/actuation.h"
#include "obs/assembler.h"
#include "obs/obs_spec.h"
#include "policy/mlp.h"
#include "scsbus/registers.h"
#include "sil.h"
#include "sil_json.h"
#include "sil_net.h"
#include "test_util.h"
#include "walkref/deployed.h"

namespace {

constexpr float kTwoPi = 6.283185307179586f;
constexpr float kQuantum = kTwoPi / 4096.0f;   // one encoder tick, radians

// Deterministic, dependency-free PRNG -- the perturbed calibration and the
// synthetic net must be identical on every machine that runs the gate.
struct Rng {
    uint64_t s = 0x2545F4914F6CDD1Dull;
    uint32_t next() {
        s ^= s << 13;
        s ^= s >> 7;
        s ^= s << 17;
        return static_cast<uint32_t>(s >> 32);
    }
    // Uniform in [lo, hi).
    float uniform(float lo, float hi) {
        const float u = static_cast<float>(next() & 0xFFFFFFu) /
                        static_cast<float>(0x1000000u);
        return lo + (hi - lo) * u;
    }
    int range(int lo, int hi) {   // inclusive
        return lo + static_cast<int>(next() % static_cast<uint32_t>(hi - lo + 1));
    }
};

// -- file helpers ----------------------------------------------------------

std::string g_tmp_prefix = "sil_test_";

bool writeText(const std::string& path, const std::string& text) {
    FILE* f = fopen(path.c_str(), "wb");
    if (!f) return false;
    const size_t n = fwrite(text.data(), 1, text.size(), f);
    fclose(f);
    return n == text.size();
}

bool writeF32LE(const std::string& path, const std::vector<float>& v) {
    FILE* f = fopen(path.c_str(), "wb");
    if (!f) return false;
    for (float x : v) {
        uint32_t u = 0;
        memcpy(&u, &x, sizeof u);
        const unsigned char b[4] = {
            static_cast<unsigned char>(u & 0xFFu),
            static_cast<unsigned char>((u >> 8) & 0xFFu),
            static_cast<unsigned char>((u >> 16) & 0xFFu),
            static_cast<unsigned char>((u >> 24) & 0xFFu)};
        if (fwrite(b, 1, 4, f) != 4) { fclose(f); return false; }
    }
    fclose(f);
    return true;
}

std::string num(double x) {
    char buf[64];
    snprintf(buf, sizeof buf, "%.9g", x);
    return buf;
}

// -- calibration fixtures --------------------------------------------------

// The nominal zero of policy joint j, as the harness writes it
// (sim/sil/harness.py Calibration.nominal): 2048 ("Set Middle Position" at
// the CAD-neutral pose) unless the joint's policy range does not fit the
// encoder around 2048 -- the shoulders' -90 ... +200 deg span 290 deg -- when
// the range is centred instead.
int nominalZero(int j) {
    const long lo = lrintf(obs::kJointLo[j] / kQuantum);
    const long hi = lrintf(obs::kJointHi[j] / kQuantum);
    if (2048 + lo >= 1 && 2048 + hi <= 4094) return 2048;
    return static_cast<int>(2048 - (lo + hi) / 2);
}

// The nominal calibration as a struct: every other servo at the default.
obs::Calibration nominalCal() {
    obs::Calibration cal;
    for (int j = 0; j < obs::kNumJoints; ++j) {
        cal.zero_steps[obs::policyToBus(j)] = nominalZero(j);
    }
    return cal;
}

// The nominal file the harness generates: every servo "Set Middle Position"-ed
// at the CAD-neutral pose (nominalZero), dir from the sim's sign convention.
std::string nominalCalJson() {
    std::string s = "[\n";
    for (int j = 0; j < obs::kNumJoints; ++j) {
        s += "  {\"bus_id\": " + num(obs::kServoId[j]) +
             ", \"zero_steps\": " + num(nominalZero(j)) + ", \"dir\": 1}";
        s += (j + 1 < obs::kNumJoints) ? ",\n" : "\n";
    }
    return s + "]\n";
}

// The perturbed file: random zeros and directions, but always ones under
// which the joint's full MJCF range still fits inside 0..4095 -- otherwise
// angleToSteps' safety clamp (which is correct, and tested in test_obs)
// would swallow the round trip and prove nothing.
std::string perturbedCalJson(Rng& rng) {
    std::string s = "[\n";
    for (int j = 0; j < obs::kNumJoints; ++j) {
        const int lo_ticks =
            static_cast<int>(ceilf(fabsf(obs::kJointLo[j]) / kQuantum)) + 1;
        const int hi_ticks =
            static_cast<int>(ceilf(fabsf(obs::kJointHi[j]) / kQuantum)) + 1;
        const int span = (lo_ticks > hi_ticks) ? lo_ticks : hi_ticks;
        int zero = 0, dir = 1;
        if (2 * span < 4095) {
            zero = rng.range(span, 4095 - span);
            dir = (rng.next() & 1u) ? 1 : -1;
        } else {
            // a range wider than half the encoder (the shoulders, lo < 0 <
            // hi): the zero's window depends on the direction
            dir = (rng.next() & 1u) ? 1 : -1;
            zero = dir > 0 ? rng.range(lo_ticks, 4095 - hi_ticks)
                           : rng.range(hi_ticks, 4095 - lo_ticks);
        }
        s += "  {\"bus_id\": " + num(obs::kServoId[j]) +
             ", \"zero_steps\": " + num(zero) + ", \"dir\": " + num(dir) + "}";
        s += (j + 1 < obs::kNumJoints) ? ",\n" : "\n";
    }
    return s + "]\n";
}

// -- 1. angle -> ticks -> angle -------------------------------------------

void checkRoundTrip(const obs::Calibration& cal, const char* what) {
    for (int j = 0; j < obs::kNumJoints; ++j) {
        const float lo = obs::kJointLo[j], hi = obs::kJointHi[j];
        for (int k = 0; k <= 64; ++k) {
            const float a =
                lo + (hi - lo) * (static_cast<float>(k) / 64.0f);
            const int32_t steps = obs::angleToSteps(j, a, cal);
            // The safety clamp must not be what is being measured.
            CHECK(steps > 0 && steps < 4095);
            const float back = obs::stepsToAngle(j, steps, cal);
            if (fabsf(back - a) > kQuantum) {
                fprintf(stderr, "  (%s joint %d a=%.6f back=%.6f)\n", what, j,
                        static_cast<double>(a), static_cast<double>(back));
            }
            CHECK(fabsf(back - a) <= kQuantum);
        }
    }
    // And the other direction: every reachable tick decodes to an angle that
    // re-encodes to the same tick.
    for (int j = 0; j < obs::kNumJoints; ++j) {
        for (int s = 200; s < 3900; s += 37) {
            const float a = obs::stepsToAngle(j, s, cal);
            if (a < obs::kJointLo[j] || a > obs::kJointHi[j]) continue;
            CHECK_EQ(obs::angleToSteps(j, a, cal), s);
        }
    }
}

void testTickRoundTrip() {
    Rng rng;
    const std::string nom = g_tmp_prefix + "cal_nominal.json";
    const std::string per = g_tmp_prefix + "cal_perturbed.json";
    CHECK(writeText(nom, nominalCalJson()));
    CHECK(writeText(per, perturbedCalJson(rng)));

    obs::Calibration cal;
    std::string err;
    CHECK(sil::loadCalibration(nom.c_str(), cal, err));
    for (int j = 0; j < obs::kNumJoints; ++j) {
        CHECK_EQ(cal.zero_steps[obs::policyToBus(j)], nominalZero(j));
        CHECK_EQ(cal.dir[obs::policyToBus(j)], 1);
    }
    checkRoundTrip(cal, "nominal");

    obs::Calibration pcal;
    CHECK(sil::loadCalibration(per.c_str(), pcal, err));
    bool any_flipped = false, any_moved = false;
    for (int j = 0; j < obs::kNumJoints; ++j) {
        const int b = obs::policyToBus(j);
        if (pcal.dir[b] == -1) any_flipped = true;
        if (pcal.zero_steps[b] != nominalZero(j)) any_moved = true;
    }
    CHECK(any_flipped);   // the perturbation must actually perturb
    CHECK(any_moved);
    checkRoundTrip(pcal, "perturbed");

    // The loader is the harness's contract too: a partial or nonsense file is
    // a hard failure, never a silent fall back to 2048.
    obs::Calibration guard;
    const std::string bad = g_tmp_prefix + "cal_bad.json";
    CHECK(writeText(bad, "[{\"bus_id\": 1, \"zero_steps\": 2048, \"dir\": 1}]"));
    CHECK(!sil::loadCalibration(bad.c_str(), guard, err));
    CHECK(writeText(bad, "[{\"bus_id\": 42, \"zero_steps\": 2048, \"dir\": 1}]"));
    CHECK(!sil::loadCalibration(bad.c_str(), guard, err));
    CHECK(!sil::loadCalibration("no/such/cal.json", guard, err));
    for (int b = 0; b < obs::kNumBusJoints; ++b) CHECK_EQ(guard.zero_steps[b], 2048);
}

// -- 2. the kServoId permutation, end to end -------------------------------

// SIL slots are bus indices (sil_lib.cpp), found by servo ID -- not ID - 1.
int slotOf(int joint) { return obs::policyToBus(joint); }

// Policy index of the joint called `name`, or -1.
int jointIndex(const char* name) {
    for (int j = 0; j < obs::kNumJoints; ++j) {
        if (strcmp(obs::kJointNames[j], name) == 0) return j;
    }
    return -1;
}

void testServoPermutationEndToEnd() {
    const std::string nom = g_tmp_prefix + "cal_nominal.json";
    CHECK_EQ(sil_init(nullptr, nom.c_str(), 1.5f), 0);
    // Raw targets: this test pins the PERMUTATION via the exact
    // action->angle->steps map; the shaper is exercised in testShaping.
    sil_set_shaper(0.0f);

    obs::Calibration cal;
    std::string err;
    CHECK(sil::loadCalibration(nom.c_str(), cal, err));

    // A distinct, decodable position per BUS SLOT, so a mis-permuted read
    // cannot accidentally agree.
    SilSensors in{};
    for (int slot = 0; slot < obs::kNumBusJoints; ++slot) {
        in.pos_ticks[slot] = static_cast<uint16_t>(2000 + 17 * slot);
        in.vel_ticks[slot] = static_cast<int16_t>(
            scsbus::toSignMag((slot % 2) ? -(3 * slot + 1) : (3 * slot + 1), 15));
    }
    in.up[2] = 1.0f;
    SilTargets out{};
    CHECK_EQ(sil_tick(&in, &out), 0);

    // Sensors: obs joint j must carry the servo whose BUS ID is kServoId[j].
    bool differs_from_identity = false;
    for (int j = 0; j < obs::kNumJoints; ++j) {
        const int32_t want_pos = scsbus::signMag(in.pos_ticks[slotOf(j)], 15);
        const float want_q = obs::stepsToAngle(j, want_pos, cal);
        CHECK_NEAR(out.obs[obs::kOffQ + j], want_q, 1e-6);

        const int32_t want_vel = scsbus::signMag(
            static_cast<uint16_t>(in.vel_ticks[slotOf(j)]), 15);
        CHECK_NEAR(out.obs[obs::kOffDq + j],
                   obs::stepsPerSecToRadPerSec(j, want_vel, cal), 1e-6);

        // What the identity mapping wiring.md claimed would have produced.
        if (slotOf(j) != j) {
            const float identity_q =
                obs::stepsToAngle(j, scsbus::signMag(in.pos_ticks[j], 15), cal);
            if (fabsf(identity_q - want_q) > 1e-6f) differs_from_identity = true;
        }
    }
    CHECK(differs_from_identity);   // the permutation is exercised, not vacuous
    CHECK_EQ(slotOf(0), 9);         // L_hip_yaw: bus index 9, servo ID 9
    CHECK_EQ(slotOf(jointIndex("R_hip_yaw")), 8);   // bus index 8, servo ID 10
    CHECK_EQ(slotOf(1), 4);         // L_hip_roll: bus index 4, servo ID 51
    CHECK_EQ(slotOf(jointIndex("R_ankle_roll")), 10);   // servo ID 11
    CHECK_EQ(slotOf(jointIndex("L_ankle_roll")), 11);   // servo ID 12

    // Targets: the SYNC WRITE view must be indexed the same way.
    float angle[obs::kNumJoints];
    obs::actionToAngles(out.action, angle);
    for (int j = 0; j < obs::kNumJoints; ++j) {
        CHECK_EQ(out.goal_ticks[slotOf(j)], obs::angleToSteps(j, angle[j], cal));
    }
    // Velocity is sign-magnitude, not two's complement. Joint 2 (L_hip_pitch,
    // servo ID 2) sits in slot 5, which was given a NEGATIVE speed: its word is 0x8004, which read as two's
    // complement would be -32764 steps/s (-50 rad/s) rather than -4 steps/s.
    // That is the vendor-UI byte-order bug, so it gets its own assertion
    // rather than riding on the loop above.
    CHECK_EQ(slotOf(2), 5);
    CHECK(out.obs[obs::kOffDq + 2] < 0.0f);
    CHECK(fabsf(out.obs[obs::kOffDq + 2]) < 0.05f);
}

// -- 3. the exported-weight reader vs an independent forward pass ----------

struct SynthNet {
    std::vector<int> sizes;
    std::vector<float> mean, sd;
    std::vector<std::vector<float>> w, b;
};

SynthNet makeSynthNet(Rng& rng) {
    SynthNet n;
    n.sizes = {obs::kObsDim, 12, 2 * obs::kActDim};
    n.mean.resize(static_cast<size_t>(obs::kObsDim));
    n.sd.resize(static_cast<size_t>(obs::kObsDim));
    for (int i = 0; i < obs::kObsDim; ++i) {
        n.mean[static_cast<size_t>(i)] = rng.uniform(-0.5f, 0.5f);
        n.sd[static_cast<size_t>(i)] = rng.uniform(0.5f, 2.0f);
    }
    for (size_t l = 0; l + 1 < n.sizes.size(); ++l) {
        const size_t in = static_cast<size_t>(n.sizes[l]);
        const size_t out = static_cast<size_t>(n.sizes[l + 1]);
        std::vector<float> w(in * out), b(out);
        for (float& x : w) x = rng.uniform(-0.3f, 0.3f);
        for (float& x : b) x = rng.uniform(-0.1f, 0.1f);
        n.w.push_back(w);
        n.b.push_back(b);
    }
    return n;
}

// The reference. Written from docs/sil-harness.md and mlp.h's description of
// brax's semantics, on purpose NOT by calling policy::.
void referenceForward(const SynthNet& n, const float* obs, float* action) {
    std::vector<float> x(static_cast<size_t>(obs::kObsDim));
    for (int i = 0; i < obs::kObsDim; ++i) {
        const size_t u = static_cast<size_t>(i);
        x[u] = (obs[i] - n.mean[u]) / n.sd[u];
    }
    for (size_t l = 0; l + 1 < n.sizes.size(); ++l) {
        const size_t in = static_cast<size_t>(n.sizes[l]);
        const size_t out = static_cast<size_t>(n.sizes[l + 1]);
        std::vector<float> y(out);
        for (size_t j = 0; j < out; ++j) y[j] = n.b[l][j];
        for (size_t i = 0; i < in; ++i) {
            for (size_t j = 0; j < out; ++j) {
                y[j] += x[i] * n.w[l][i * out + j];   // row-major (in, out)
            }
        }
        const bool last = (l + 2 == n.sizes.size());
        if (!last) {
            for (size_t j = 0; j < out; ++j) {
                y[j] = y[j] / (1.0f + expf(-y[j]));   // swish
            }
        }
        x.swap(y);
    }
    for (int i = 0; i < obs::kActDim; ++i) {
        action[i] = tanhf(x[static_cast<size_t>(i)]);
    }
}

std::string sidecarJson(const SynthNet& n) {
    std::string s = "{\n  \"layer_sizes\": [";
    for (size_t i = 0; i < n.sizes.size(); ++i) {
        s += (i ? ", " : "") + num(n.sizes[i]);
    }
    s += "],\n  \"activation\": \"swish\",\n  \"obs_dim\": " +
         num(obs::kObsDim) + ",\n  \"act_dim\": " + num(obs::kActDim) +
         ",\n  \"normalizer\": {\n    \"mean\": [";
    for (size_t i = 0; i < n.mean.size(); ++i) {
        s += (i ? ", " : "") + num(static_cast<double>(n.mean[i]));
    }
    s += "],\n    \"std\": [";
    for (size_t i = 0; i < n.sd.size(); ++i) {
        s += (i ? ", " : "") + num(static_cast<double>(n.sd[i]));
    }
    return s + "]\n  }\n}\n";
}

void testExportedWeights() {
    Rng rng;
    rng.s = 0x9E3779B97F4A7C15ull;
    const SynthNet n = makeSynthNet(rng);

    std::vector<float> blob;
    for (size_t l = 0; l < n.w.size(); ++l) {
        blob.insert(blob.end(), n.w[l].begin(), n.w[l].end());
        blob.insert(blob.end(), n.b[l].begin(), n.b[l].end());
    }
    const std::string wpath = g_tmp_prefix + "net.silw";
    CHECK(writeF32LE(wpath, blob));
    CHECK(writeText(wpath + ".json", sidecarJson(n)));

    sil::LoadedNet loaded;
    std::string err;
    if (!loaded.load(wpath.c_str(), err)) {
        fprintf(stderr, "  load failed: %s\n", err.c_str());
    }
    CHECK(loaded.load(wpath.c_str(), err));
    CHECK_EQ(loaded.obsDim(), obs::kObsDim);
    CHECK_EQ(loaded.actDim(), obs::kActDim);
    CHECK(!loaded.builtin());

    for (int c = 0; c < 5; ++c) {
        std::vector<float> o(static_cast<size_t>(obs::kObsDim));
        for (float& x : o) x = rng.uniform(-3.0f, 3.0f);
        float got[obs::kActDim], want[obs::kActDim];
        loaded.forward(o.data(), got);
        referenceForward(n, o.data(), want);
        for (int i = 0; i < obs::kActDim; ++i) CHECK_NEAR(got[i], want[i], 1e-5);
    }

    // A run exported with the wrong activation must be refused, not run
    // through swish and quietly believed.
    std::string bad = sidecarJson(n);
    const size_t at = bad.find("\"swish\"");
    CHECK(at != std::string::npos);
    bad.replace(at, 7, "\"tanh\"");
    CHECK(writeText(wpath + ".json", bad));
    sil::LoadedNet refused;
    CHECK(!refused.load(wpath.c_str(), err));
    CHECK(err.find("swish") != std::string::npos);
    CHECK(writeText(wpath + ".json", sidecarJson(n)));

    // A truncated blob is a size mismatch, not a buffer overrun.
    const std::string trunc = g_tmp_prefix + "trunc.silw";
    std::vector<float> half(blob.begin(), blob.begin() + 8);
    CHECK(writeF32LE(trunc, half));
    CHECK(writeText(trunc + ".json", sidecarJson(n)));
    CHECK(!refused.load(trunc.c_str(), err));

    // A missing sidecar names the paths it tried.
    CHECK(!refused.load("no/such/net.silw", err));

    // And the whole thing works through the C ABI.
    const std::string nom = g_tmp_prefix + "cal_nominal.json";
    CHECK_EQ(sil_init(wpath.c_str(), nom.c_str(), 1.5f), 0);
    SilSensors in{};
    for (int s = 0; s < obs::kNumBusJoints; ++s) in.pos_ticks[s] = 2048;
    in.up[2] = 1.0f;
    SilTargets out{};
    CHECK_EQ(sil_tick(&in, &out), 0);
    float want[obs::kActDim];
    referenceForward(n, out.obs, want);
    for (int i = 0; i < obs::kActDim; ++i) CHECK_NEAR(out.action[i], want[i], 1e-5);
}

// -- 4. one tick with zeroed sensors --------------------------------------

void testZeroedSmoke() {
    const std::string nom = g_tmp_prefix + "cal_nominal.json";
    CHECK_EQ(sil_init(nullptr, nom.c_str(), 1.5f), 0);

    SilSensors in{};        // every channel zero, including pos_ticks
    SilTargets out{};
    CHECK_EQ(sil_tick(&in, &out), 0);

    for (int i = 0; i < obs::kObsDim; ++i) CHECK(isfinite(out.obs[i]));
    for (int i = 0; i < obs::kActDim; ++i) {
        CHECK(isfinite(out.action[i]));
        CHECK(out.action[i] >= -1.0f && out.action[i] <= 1.0f);
    }
    for (int j = 0; j < obs::kNumJoints; ++j) CHECK(out.goal_ticks[j] <= 4095);

    // The documented layout, channel by channel.
    for (int j = 0; j < obs::kNumJoints; ++j) {
        // Tick 0 with a nominal calibration reads as -pi: the servo says 0,
        // the zero is 2048 (a centred wide joint's: its own zero). That is
        // the honest answer, not a bug.
        CHECK_NEAR(out.obs[obs::kOffQ + j],
                   -static_cast<float>(nominalZero(j)) * kQuantum, 1e-3);
        CHECK_NEAR(out.obs[obs::kOffDq + j], 0.0, 0.0);
        CHECK_NEAR(out.obs[obs::kOffPrevAction + j], 0.0, 0.0);
    }
    for (int i = 0; i < 3; ++i) {
        CHECK_NEAR(out.obs[obs::kOffUp + i], 0.0, 0.0);
        CHECK_NEAR(out.obs[obs::kOffLinVel + i], 0.0, 0.0);   // no sensor
        CHECK_NEAR(out.obs[obs::kOffGyro + i], 0.0, 0.0);
    }
    CHECK_NEAR(out.obs[obs::kOffHeight], 0.0, 0.0);           // no sensor
    // ctrl_task advances the clock BEFORE assembling, so the first tick is
    // already one control step into the gait cycle -- UNLESS the run's
    // contract freezes the clock at a plain stand (kClockStandFreeze) and
    // this tick's command IS a plain stand, as here (cmd all zero).
    const float phase = obs::kClockStandFreeze
                            ? 0.0f
                            : kTwoPi * obs::kControlDt * 1.5f;
    CHECK_NEAR(out.obs[obs::kOffPhase + 0], sinf(phase), 1e-6);
    CHECK_NEAR(out.obs[obs::kOffPhase + 1], cosf(phase), 1e-6);
    // The command is all zero, except where the compiled-in net has a frozen
    // command channel: that one is pinned to its trained value
    // (policy/mlp.h pinFrozen) -- e.g. the crouch of a run trained at 1 only.
    for (int i = 0; i < obs::kNumCmd; ++i) {
        const int k = obs::kOffCmd + i;
        CHECK_NEAR(out.obs[k], policy::isFrozen(k) ? policy::kNormMean[k] : 0.0f, 0.0);
    }
    // First tick after a reset: every history slot is this frame (env.reset()).
    for (int h = 1; h < obs::kHistLen; ++h) {
        for (int i = 0; i < obs::kFrameDim; ++i) {
            CHECK_NEAR(out.obs[h * obs::kFrameDim + i], out.obs[i], 0.0);
        }
    }
}

// -- 5. tick sequencing vs ctrl_task --------------------------------------

void testSequencingAndReset() {
    const std::string nom = g_tmp_prefix + "cal_nominal.json";
    CHECK_EQ(sil_init(nullptr, nom.c_str(), 1.5f), 0);

    SilSensors in{};
    for (int s = 0; s < obs::kNumBusJoints; ++s) {
        in.pos_ticks[s] = static_cast<uint16_t>(2048 + 5 * s);
    }
    in.up[2] = 1.0f;
    in.cmd[3] = 1.0f;
    // A walking command, so the stand-freeze gate lets the clock run: the
    // phase checks below are about the ADVANCEMENT math, not the gate.
    in.cmd[0] = 0.4f;

    SilTargets t1{}, t2{};
    CHECK_EQ(sil_tick(&in, &t1), 0);
    CHECK_EQ(sil_tick(&in, &t2), 0);

    // prev_action at tick 2 is tick 1's action; history slot 1 is tick 1's
    // frame. Both would still "look fine" if the push happened before the
    // policy ran, which is why they are checked explicitly.
    for (int j = 0; j < obs::kActDim; ++j) {
        CHECK_NEAR(t2.obs[obs::kOffPrevAction + j], t1.action[j], 0.0);
    }
    for (int i = 0; i < obs::kFrameDim; ++i) {
        CHECK_NEAR(t2.obs[obs::kFrameDim + i], t1.obs[i], 0.0);
    }
    // The clock keeps advancing.
    // ... at the speed-clock rate for cmd vx 0.4 (kSpeedClock; x1 when off)
    const float sc = obs::GaitClock::speedScale(0.4f);
    const float p1 = kTwoPi * obs::kControlDt * 1.5f * sc;
    CHECK_NEAR(t2.obs[obs::kOffPhase + 0], sinf(2.0f * p1), 1e-6);
    if (obs::kSpeedClock) {
        // the mirror of env_mjx.speed_clock_scale: clip(sqrt(v/0.35), lo, hi)
        CHECK_NEAR(sc, fminf(fmaxf(sqrtf(0.4f / 0.35f), obs::kSpeedClockLo),
                             obs::kSpeedClockHi), 1e-6);
        CHECK_NEAR(obs::GaitClock::speedScale(0.0f), obs::kSpeedClockLo, 1e-6);
        CHECK_NEAR(obs::GaitClock::speedScale(9.0f), obs::kSpeedClockHi, 1e-6);
    }

    // Reset must make tick 1 reproducible bit for bit.
    for (int k = 0; k < 5; ++k) CHECK_EQ(sil_tick(&in, &t2), 0);
    sil_reset();
    SilTargets again{};
    CHECK_EQ(sil_tick(&in, &again), 0);
    for (int i = 0; i < obs::kObsDim; ++i) CHECK_NEAR(again.obs[i], t1.obs[i], 0.0);
    for (int i = 0; i < obs::kActDim; ++i) {
        CHECK_NEAR(again.action[i], t1.action[i], 0.0);
    }
    for (int j = 0; j < obs::kNumJoints; ++j) {
        CHECK_EQ(again.goal_ticks[j], t1.goal_ticks[j]);
    }

    // A different gait frequency is honoured.
    CHECK_EQ(sil_init(nullptr, nom.c_str(), 1.25f), 0);
    SilTargets slow{};
    CHECK_EQ(sil_tick(&in, &slow), 0);
    CHECK_NEAR(slow.obs[obs::kOffPhase + 0],
               sinf(kTwoPi * obs::kControlDt * 1.25f * sc), 1e-6);

    // No frequency given: the policy's own clock (obs_spec.h).
    CHECK_EQ(sil_init(nullptr, nom.c_str(), 0.0f), 0);
    SilTargets own{};
    CHECK_EQ(sil_tick(&in, &own), 0);
    CHECK_NEAR(own.obs[obs::kOffPhase + 0],
               sinf(kTwoPi * obs::kControlDt * obs::kGaitFreqHz * sc), 1e-6);
    CHECK_EQ(sil_init(nullptr, nom.c_str(), 1.25f), 0);
    CHECK_EQ(sil_tick(&in, &slow), 0);

    // Stand-freeze regression (2026-08-30): a plain-stand tick must HOLD the
    // phase. sil_lib ran the clock unconditionally for the whole v22fix era
    // and the SIL column under-scored every freeze-trained run (39 vs 69 of
    // 144 for loco_v22fix_e_s128).
    if (obs::kClockStandFreeze) {
        in.cmd[0] = 0.0f;
        SilTargets hold{};
        CHECK_EQ(sil_tick(&in, &hold), 0);
        CHECK_NEAR(hold.obs[obs::kOffPhase + 0],
                   slow.obs[obs::kOffPhase + 0], 1e-6);
        CHECK_NEAR(hold.obs[obs::kOffPhase + 1],
                   slow.obs[obs::kOffPhase + 1], 1e-6);
    }
}

// -- 5b. command shaping (sil_abi 2) ----------------------------------------

void testShaping() {
    const std::string nom = g_tmp_prefix + "cal_nominal.json";
    // The synth net testExportedWeights wrote: nonzero weights, so the raw
    // targets actually differ from the seed pose and shaping is observable.
    // (The builtin placeholder weights could legally emit action == 0, which
    // would make every assertion here vacuous.)
    const std::string wpath = g_tmp_prefix + "net.silw";
    CHECK_EQ(sil_init(wpath.c_str(), nom.c_str(), 1.5f), 0);

    SilSensors in{};
    for (int s = 0; s < obs::kNumBusJoints; ++s) in.pos_ticks[s] = 2048;
    in.up[2] = 1.0f;
    in.cmd[3] = 1.0f;

    // Raw reference: same sensors, shaping off. Speeds must be 0 (the legacy
    // wire image: unlimited slew).
    sil_set_shaper(0.0f);
    SilTargets raw{};
    CHECK_EQ(sil_tick(&in, &raw), 0);
    for (int j = 0; j < obs::kNumJoints; ++j) CHECK_EQ(raw.goal_speed[j], 0);

    // Shaped: bit-for-bit the same policy (the shaper is downstream of it),
    // and the first tick is seeded from the SENSED position, so every goal
    // sits exactly k^3 of the way from the seed to the raw target.
    sil_reset();
    sil_set_shaper(obs::kShaperPoleHz);
    SilTargets shp{};
    CHECK_EQ(sil_tick(&in, &shp), 0);
    for (int j = 0; j < obs::kActDim; ++j) {
        CHECK_NEAR(shp.action[j], raw.action[j], 0.0);
    }
    const float k = 1.0f - expf(-2.0f * 3.14159265358979f *
                                obs::kShaperPoleHz * obs::kControlDt);
    const obs::Calibration cal = nominalCal();   // matches the file
    float target[obs::kNumJoints];
    obs::actionToAngles(raw.action, target);
    for (int j = 0; j < obs::kNumJoints; ++j) {
        const int slot = slotOf(j);
        const float seed = obs::stepsToAngle(j, 2048, cal);   // as sensed
        const float want = seed + k * k * k * (target[j] - seed);
        const int32_t want_steps = obs::angleToSteps(j, want, cal);
        CHECK(abs(static_cast<int>(shp.goal_ticks[slot]) - want_steps) <= 1);
        // Between the seed and the raw goal, never past either.
        const int lo = want_steps < 2048 ? want_steps - 1 : 2047;
        const int hi = want_steps < 2048 ? 2049 : want_steps + 1;
        CHECK(static_cast<int>(shp.goal_ticks[slot]) >= lo);
        CHECK(static_cast<int>(shp.goal_ticks[slot]) <= hi);
        // The streamed speed closes the measured gap in one tick.
        CHECK_EQ(shp.goal_speed[slot],
                 obs::goalSpeedSteps(
                     static_cast<int32_t>(shp.goal_ticks[slot]), 2048));
    }

    // Successive ticks keep moving the shaped goals toward the raw ones --
    // the staircase became a trajectory, not a different destination. The
    // gait phase advances between ticks so the raw target drifts a little;
    // the check is aggregate, against the CURRENT tick's raw map.
    SilTargets t2{}, t3{};
    CHECK_EQ(sil_tick(&in, &t2), 0);
    CHECK_EQ(sil_tick(&in, &t3), 0);
    float raw_t3[obs::kNumJoints];
    obs::actionToAngles(t3.action, raw_t3);
    long sum_d1 = 0, sum_d3 = 0;
    for (int j = 0; j < obs::kNumJoints; ++j) {
        const int slot = slotOf(j);
        const int raw3 = obs::angleToSteps(j, raw_t3[j], cal);
        sum_d1 += labs(static_cast<long>(shp.goal_ticks[slot]) - raw3);
        sum_d3 += labs(static_cast<long>(t3.goal_ticks[slot]) - raw3);
    }
    CHECK(sum_d1 > 10);            // shaping had something to smooth
    CHECK(2 * sum_d3 < sum_d1);    // and two ticks closed most of it
}

// -- 5b'. the stance trim on the gait clock (sil_set_trim, ctrl_task `trim policy on`) ---------
// Downstream of the policy: the actions are bit-identical with it on or off, only the two hip rolls
// move (each while its leg is the stance leg, and while its fade finishes as the driver's residual), and
// by the learned T once the raise has ramped it in (a level, still torso: e = 0, so hike = T).
void testTrimOnClock() {
    const std::string nom = g_tmp_prefix + "cal_nominal.json";
    const std::string wpath = g_tmp_prefix + "net.silw";
    CHECK_EQ(sil_init(wpath.c_str(), nom.c_str(), 1.5f), 0);
    sil_set_shaper(0.0f);
    SilSensors in{};
    for (int s = 0; s < obs::kNumBusJoints; ++s) in.pos_ticks[s] = 2048;
    in.up[2] = 1.0f;
    in.cmd[0] = 0.3f;                   // walking: the clock runs and the trim's gate is open
    in.cmd[3] = 1.0f;
    constexpr int kN = 150;
    static SilTargets off[kN], on[kN];
    CHECK_EQ(sil_set_trim(0, 0.25f, 1.0f, 0.0f, 0.0f), 0);
    sil_reset();
    for (int t = 0; t < kN; ++t) CHECK_EQ(sil_tick(&in, &off[t]), 0);
    sil_reset();
    CHECK_EQ(sil_set_trim(1, 0.25f, 1.0f, 0.10f, 0.06f), 0);
    int il = -1, ir = -1;
    for (int j = 0; j < obs::kNumJoints; ++j) {
        if (!strcmp(obs::kJointNames[j], "L_hip_roll")) il = j;
        if (!strcmp(obs::kJointNames[j], "R_hip_roll")) ir = j;
    }
    CHECK(il >= 0 && ir >= 0);
    int moved_l = 0, moved_r = 0, both = 0;
    float hike_max = 0.0f;
    for (int t = 0; t < kN; ++t) {
        CHECK_EQ(sil_tick(&in, &on[t]), 0);
        float st[4];
        sil_trim_state(st);
        if (st[0] > hike_max) hike_max = st[0];
        for (int j = 0; j < obs::kActDim; ++j) CHECK_NEAR(on[t].action[j], off[t].action[j], 0.0);
        for (int j = 0; j < obs::kNumJoints; ++j) {
            if (j == il || j == ir) continue;
            CHECK_EQ(on[t].goal_ticks[slotOf(j)], off[t].goal_ticks[slotOf(j)]);
        }
        const bool dl = on[t].goal_ticks[slotOf(il)] != off[t].goal_ticks[slotOf(il)];
        const bool dr = on[t].goal_ticks[slotOf(ir)] != off[t].goal_ticks[slotOf(ir)];
        moved_l += dl;
        moved_r += dr;
        both += dl && dr;
    }
    CHECK(moved_l > 5 && moved_r > 5);  // each hip, in its own stance
    CHECK(both > 0);                    // the last chain's fade overlaps the next (the driver's residual)
    CHECK(hike_max > 0.095f && hike_max <= 0.1f + 1e-6f);   // T_L ramped in fully, e = 0
    float st[4];
    sil_trim_state(st);
    CHECK_NEAR(st[1], 0.10f, 1e-6);     // e = 0: T does not learn
    CHECK_NEAR(st[2], 0.06f, 1e-6);
    CHECK_EQ(sil_set_trim(0, 0.25f, 1.0f, 0.0f, 0.0f), 0);
    sil_reset();
}

// -- 5c. motion limiting (sil_abi 4) ----------------------------------------

void testLimiting() {
    const std::string nom = g_tmp_prefix + "cal_nominal.json";
    const std::string wpath = g_tmp_prefix + "net.silw";
    CHECK_EQ(sil_init(wpath.c_str(), nom.c_str(), 1.5f), 0);
    const obs::Calibration cal = nominalCal();   // matches the file
    std::string err;

    // Boot state: off, in the spec too.
    {
        siljson::Value v;
        CHECK(siljson::parse(sil_spec(), v, err));
        const siljson::Value* lim = v.get("limiter");
        CHECK(lim && lim->isObj());
        const siljson::Value* d = lim ? lim->get("on") : nullptr;
        CHECK(d && d->type == siljson::Value::kBool && !d->b);
        d = lim ? lim->get("max_taps") : nullptr;
        CHECK(d && static_cast<int>(d->num) == obs::kLimitMaxTaps);
    }

    SilSensors in{};
    for (int s = 0; s < obs::kNumBusJoints; ++s) in.pos_ticks[s] = 2048;
    in.up[2] = 1.0f;
    in.cmd[3] = 1.0f;
    float seed[obs::kNumJoints];
    for (int j = 0; j < obs::kNumJoints; ++j) seed[j] = obs::stepsToAngle(j, 2048, cal);

    // Shaper off, limiter on: the goals are the compiled limiter's trace of
    // the raw targets from the sensed seed, and the speeds its velocity.
    constexpr int kT = 12;
    sil_set_shaper(0.0f);
    sil_set_limiter(150.0f, 1500.0f, 0.0f);
    sil_reset();
    obs::MotionLimiter ref;
    ref.configure(150.0f * obs::kDegToRad, 1500.0f * obs::kDegToRad, 0.0f,
                  obs::kControlDt);
    ref.reset(seed);
    float tgt_rows[kT * obs::kNumJoints];
    long moved = 0;
    for (int t = 0; t < kT; ++t) {
        SilTargets o{};
        CHECK_EQ(sil_tick(&in, &o), 0);
        float* tg = tgt_rows + t * obs::kNumJoints;
        obs::actionToAngles(o.action, tg);
        float p[obs::kNumJoints], v[obs::kNumJoints];
        ref.update(tg, p, v);
        for (int j = 0; j < obs::kNumJoints; ++j) {
            const int slot = slotOf(j);
            CHECK_EQ(o.goal_ticks[slot], obs::angleToSteps(j, p[j], cal));
            CHECK_EQ(o.goal_speed[slot], obs::limitGoalSpeedSteps(v[j]));
            moved += labs(static_cast<long>(o.goal_ticks[slot]) - 2048);
        }
    }
    CHECK(moved > 10);       // the synth net asks for motion; it was limited
    // ... and sil_limit_trace (the pure entry point the python pins use) is
    // that same law, bit for bit.
    {
        float pos[kT * obs::kNumJoints], vel[kT * obs::kNumJoints];
        CHECK_EQ(sil_limit_trace(150.0f, 1500.0f, 0.0f, kT, seed, tgt_rows, pos, vel), 1);
        obs::MotionLimiter r2;
        r2.configure(150.0f * obs::kDegToRad, 1500.0f * obs::kDegToRad, 0.0f,
                     obs::kControlDt);
        r2.reset(seed);
        for (int t = 0; t < kT; ++t) {
            float p[obs::kNumJoints], v[obs::kNumJoints];
            r2.update(tgt_rows + t * obs::kNumJoints, p, v);
            for (int j = 0; j < obs::kNumJoints; ++j) {
                CHECK_NEAR(pos[t * obs::kNumJoints + j], p[j], 0.0);
                CHECK_NEAR(vel[t * obs::kNumJoints + j], v[j], 0.0);
            }
        }
        CHECK_EQ(sil_limit_trace(200.0f, 2000.0f, 20000.0f, kT, seed, tgt_rows, pos, vel), 10);
        CHECK(sil_limit_trace(200.0f, 2000.0f, 0.0f, -1, seed, tgt_rows, pos, vel) < 0);
        CHECK(sil_limit_trace(200.0f, 2000.0f, 0.0f, 1, nullptr, tgt_rows, pos, vel) < 0);
    }

    // Shaper AND limiter: the chain is shaper -> limiter, both seeded at the
    // sensed q.
    sil_set_shaper(obs::kShaperPoleHz);
    sil_set_limiter(200.0f, 2000.0f, 20000.0f);
    sil_reset();
    obs::CommandShaper sh;
    sh.reset(seed);
    obs::MotionLimiter r3;
    r3.configure(200.0f * obs::kDegToRad, 2000.0f * obs::kDegToRad,
                 20000.0f * obs::kDegToRad, obs::kControlDt);
    r3.reset(seed);
    for (int t = 0; t < kT; ++t) {
        SilTargets o{};
        CHECK_EQ(sil_tick(&in, &o), 0);
        float a[obs::kNumJoints], p[obs::kNumJoints], v[obs::kNumJoints];
        obs::actionToAngles(o.action, a);
        sh.update(a, a);
        r3.update(a, p, v);
        for (int j = 0; j < obs::kNumJoints; ++j) {
            CHECK_EQ(o.goal_ticks[slotOf(j)], obs::angleToSteps(j, p[j], cal));
            CHECK_EQ(o.goal_speed[slotOf(j)], obs::limitGoalSpeedSteps(v[j]));
        }
    }
    {
        siljson::Value v;
        CHECK(siljson::parse(sil_spec(), v, err));
        const siljson::Value* lim = v.get("limiter");
        const siljson::Value* d = lim ? lim->get("on") : nullptr;
        CHECK(d && d->b);
        d = lim ? lim->get("taps") : nullptr;
        CHECK(d && static_cast<int>(d->num) == 10);
        d = lim ? lim->get("vmax_deg_s") : nullptr;
        CHECK(d && fabs(d->num - 200.0) < 1e-6);
    }

    // Off again: the shaped wire image, goal speed from the measured gap.
    sil_set_limiter(0.0f, 2000.0f, 0.0f);
    sil_reset();
    SilTargets o{};
    CHECK_EQ(sil_tick(&in, &o), 0);
    for (int j = 0; j < obs::kNumJoints; ++j) {
        CHECK_EQ(o.goal_speed[slotOf(j)],
                 obs::goalSpeedSteps(static_cast<int32_t>(o.goal_ticks[slotOf(j)]), 2048));
    }
    sil_set_shaper(obs::kShaperPoleHz);
}

// -- 6. sil_spec ----------------------------------------------------------

void testSpec() {
    const std::string nom = g_tmp_prefix + "cal_nominal.json";
    CHECK_EQ(sil_init(nullptr, nom.c_str(), 1.5f), 0);

    siljson::Value v;
    std::string err;
    if (!siljson::parse(sil_spec(), v, err)) {
        fprintf(stderr, "  sil_spec is not valid JSON: %s\n  %s\n", err.c_str(),
                sil_spec());
    }
    CHECK(siljson::parse(sil_spec(), v, err));
    CHECK(v.isObj());

    const siljson::Value* d = v.get("obs_dim");
    CHECK(d && d->isNum() && static_cast<int>(d->num) == obs::kObsDim);
    d = v.get("num_joints");
    CHECK(d && static_cast<int>(d->num) == obs::kNumJoints);
    d = v.get("act_dim");
    CHECK(d && static_cast<int>(d->num) == obs::kActDim);
    d = v.get("num_cmd");
    CHECK(d && static_cast<int>(d->num) == obs::kNumCmd);
    d = v.get("hist_len");
    CHECK(d && static_cast<int>(d->num) == obs::kHistLen);
    d = v.get("frame_dim");
    CHECK(d && static_cast<int>(d->num) == obs::kFrameDim);

    // The permutation and its indexing convention are published, not implied.
    d = v.get("servo_id");
    std::vector<int> ids;
    CHECK(d && d->asInts(ids) &&
          ids.size() == static_cast<size_t>(obs::kNumJoints));
    for (int j = 0; j < obs::kNumJoints; ++j) {
        CHECK_EQ(ids[static_cast<size_t>(j)], obs::kServoId[j]);
    }
    d = v.get("sensor_index");
    CHECK(d && d->isStr() && d->str == "bus_index");

    d = v.get("spec_hash");
    CHECK(d && d->isStr() && d->str.size() == 18);   // 0x + 16 hex digits
    d = v.get("ready");
    CHECK(d && d->type == siljson::Value::kBool && d->b);

    // sil_abi 2: the shaper block, with pole_hz tracking sil_set_shaper.
    // cppcheck-suppress nullPointerRedundantCheck -- the CHECK macro records a
    // failure but does not abort; a null here is a failing test, not a bug.
    const siljson::Value* sh = v.get("shaper");
    CHECK(sh && sh->isObj());
    // cppcheck-suppress nullPointerRedundantCheck -- same as `sh` above.
    d = sh->get("pole_hz");
    CHECK(d && d->isNum());
    // cppcheck-suppress nullPointerRedundantCheck -- CHECK records, not aborts.
    CHECK_NEAR(d->num, obs::kShaperPoleHz, 1e-6);   // init == boot default
    d = sh->get("stages");
    CHECK(d && static_cast<int>(d->num) == 3);
    d = sh->get("speed_max");
    CHECK(d && static_cast<int>(d->num) == obs::kGoalSpeedMax);
    sil_set_shaper(3.5f);
    siljson::Value v2;      // parse() APPENDS into a reused Value; start fresh
    CHECK(siljson::parse(sil_spec(), v2, err));
    sh = v2.get("shaper");
    d = sh ? sh->get("pole_hz") : nullptr;
    CHECK(d && fabs(d->num - 3.5) < 1e-6);
    sil_set_shaper(obs::kShaperPoleHz);

    const siljson::Value* p = v.get("policy");
    // cppcheck-suppress nullPointerRedundantCheck -- same as `sh` above.
    CHECK(p && p->isObj());
    // cppcheck-suppress nullPointerRedundantCheck -- CHECK records, not aborts.
    d = p->get("activation");
    CHECK(d && d->str == "swish");
    d = p->get("builtin");
    CHECK(d && d->b);      // sil_init(nullptr, ...) uses the compiled weights

    // Callable before init, too -- the harness reads it to decide what to send.
    CHECK(sil_spec() != nullptr);
    CHECK(strlen(sil_spec()) > 100);
}

// -- 6b. the bus slots the policy does not drive (sil_abi 3) --------------
// The arrays are 17 wide, bus order. Slots no policy joint maps to are
// sensed but never observed, and their goals HOLD: the run's trained target
// for a servo it holds (obs_spec.h kHeld*: the neck, under a run that drives
// the arms), else the position sensed on the first tick after a reset --
// ctrl_task's hold for a fitted servo the policy does not drive. And a
// calibration file may carry those servos too.
//
// The goal a non-policy slot holds, given what it sensed after the reset.
int32_t holdOf(int b, int32_t sensed, const obs::Calibration& cal) {
    const int h = obs::heldIndexOfBus(b);
    return h >= 0 ? obs::busAngleToStepsRaw(b, obs::kHeldTarget[h], cal)
                  : sensed;
}

void testBusSlots() {
    const std::string nom = g_tmp_prefix + "cal_nominal.json";
    CHECK_EQ(sil_init(nullptr, nom.c_str(), 1.5f), 0);
    const obs::Calibration ncal = nominalCal();   // matches the file
    SilSensors in{};
    for (int b = 0; b < obs::kNumBusJoints; ++b) {
        in.pos_ticks[b] = static_cast<uint16_t>(1500 + 40 * b);
    }
    in.up[2] = 1.0f;
    in.cmd[3] = 1.0f;
    SilTargets first{};
    CHECK_EQ(sil_tick(&in, &first), 0);
    int held = 0;
    for (int b = 0; b < obs::kNumBusJoints; ++b) {
        if (obs::busToPolicy(b) >= 0) continue;
        ++held;
        const int32_t hold = holdOf(b, in.pos_ticks[b], ncal);
        CHECK_EQ(first.goal_ticks[b], hold);
        // shaping on (the boot default): the speed that closes the gap in a
        // tick (the floor for a sensed hold), never 0 (unlimited)
        CHECK_EQ(first.goal_speed[b], obs::goalSpeedSteps(hold,
                                                          in.pos_ticks[b]));
    }
    CHECK_EQ(held, obs::kNumBusJoints - obs::kNumJoints);
    // Moving a held servo's sensor does not move its goal (it HOLDS), and
    // does not reach the observation either.
    SilSensors moved = in;
    for (int b = 0; b < obs::kNumBusJoints; ++b) {
        if (obs::busToPolicy(b) < 0) moved.pos_ticks[b] = 3000;
    }
    SilTargets second{};
    CHECK_EQ(sil_tick(&moved, &second), 0);
    for (int b = 0; b < obs::kNumBusJoints; ++b) {
        if (obs::busToPolicy(b) >= 0) continue;
        CHECK_EQ(second.goal_ticks[b], holdOf(b, in.pos_ticks[b], ncal));
    }
    // ... until a reset, which takes the hold afresh.
    sil_reset();
    SilTargets third{};
    CHECK_EQ(sil_tick(&moved, &third), 0);
    for (int b = 0; b < obs::kNumBusJoints; ++b) {
        if (obs::busToPolicy(b) >= 0) continue;
        CHECK_EQ(third.goal_ticks[b], holdOf(b, 3000, ncal));
    }

    // A calibration file with every bus servo loads; the extra rows land on
    // their servos' slots and the policy's rows are unchanged.
    std::string all = "[\n";
    for (int b = 0; b < obs::kNumBusJoints; ++b) {
        all += "  {\"bus_id\": " + num(obs::kBusServoId[b]) +
               ", \"zero_steps\": " + num(1900 + b) + ", \"dir\": 1}";
        all += (b + 1 < obs::kNumBusJoints) ? ",\n" : "\n";
    }
    all += "]\n";
    const std::string full = g_tmp_prefix + "cal_bus.json";
    CHECK(writeText(full, all));
    obs::Calibration cal;
    std::string err;
    CHECK(sil::loadCalibration(full.c_str(), cal, err));
    for (int b = 0; b < obs::kNumBusJoints; ++b) {
        CHECK_EQ(cal.zero_steps[b], 1900 + b);
    }
    // ... but one that leaves out a servo the POLICY drives is refused.
    std::string partial = "[\n";
    int written = 0;
    for (int b = 0; b < obs::kNumBusJoints; ++b) {
        if (obs::kBusServoId[b] == obs::kServoId[0]) continue;
        partial += std::string(written ? ",\n" : "") + "  {\"bus_id\": " +
                   num(obs::kBusServoId[b]) +
                   ", \"zero_steps\": 2048, \"dir\": 1}";
        ++written;
    }
    partial += "\n]\n";
    CHECK(writeText(full, partial));
    obs::Calibration guard;
    CHECK(!sil::loadCalibration(full.c_str(), guard, err));

    // The spec publishes the bus map the arrays are laid out by.
    siljson::Value v;
    CHECK(siljson::parse(sil_spec(), v, err));
    const siljson::Value* d = v.get("sil_abi");
    CHECK(d && static_cast<int>(d->num) == 4);
    d = v.get("num_bus_joints");
    CHECK(d && static_cast<int>(d->num) == obs::kNumBusJoints);
    d = v.get("bus_servo_id");
    std::vector<int> ids;
    CHECK(d && d->asInts(ids) &&
          ids.size() == static_cast<size_t>(obs::kNumBusJoints));
    for (int b = 0; b < obs::kNumBusJoints && b < static_cast<int>(ids.size());
         ++b) {
        CHECK_EQ(ids[static_cast<size_t>(b)], obs::kBusServoId[b]);
    }
    d = v.get("bus_joint_names");
    CHECK(d && d->isArr() &&
          d->arr.size() == static_cast<size_t>(obs::kNumBusJoints));
    static_assert(sizeof(SilSensors{}.pos_ticks) / sizeof(uint16_t) ==
                      static_cast<size_t>(obs::kNumBusJoints),
                  "the SIL arrays are the bus's width");
}

// -- 7. error paths -------------------------------------------------------

void testErrors() {
    CHECK(sil_init("no/such/weights.silw", nullptr, 1.5f) != 0);
    CHECK(strlen(sil_last_error()) > 0);
    // A failed init leaves the library unusable rather than half-configured.
    SilSensors in{};
    SilTargets out{};
    CHECK(sil_tick(&in, &out) != 0);
    CHECK(sil_init(nullptr, "no/such/cal.json", 1.5f) != 0);

    // No weights and no calibration is the documented "use the firmware's
    // own" path, and it must work.
    CHECK_EQ(sil_init(nullptr, nullptr, 0.0f), 0);
    CHECK_EQ(sil_tick(&in, &out), 0);
    CHECK(sil_tick(nullptr, &out) != 0);
    CHECK(sil_tick(&in, nullptr) != 0);
}

// -- 8. a get-up build: the reference plays, and what does not lie down is refused -------------
void testGetup() {
    const std::string nom = g_tmp_prefix + "cal_nominal.json";
    CHECK_EQ(sil_init(nullptr, nom.c_str(), 0.0f), 0);
    sil_set_shaper(0.0f);
    sil_set_getup(1);
    SilSensors in{};
    for (int s = 0; s < obs::kNumBusJoints; ++s) in.pos_ticks[s] = 2048;
    in.cmd[0] = 0.4f;                                  // the link's command: a get-up ignores it
    SilTargets out{};
    float st[4];
    CHECK(sil_set_attitude(nullptr) != 0);
    if (!getup::kFitted) {
        CHECK_EQ(sil_tick(&in, &out), 0);              // no reference: nothing changes
        sil_getup_state(st);
        CHECK_EQ(static_cast<int>(st[0]), SIL_GETUP_IDLE);
        CHECK(sil_set_getup_residual(0.1f) != 0);
        sil_set_shaper(obs::kShaperPoleHz);
        return;
    }
    const obs::Calibration cal = nominalCal();
    const float back[4] = {sqrtf(0.5f), 0.0f, -sqrtf(0.5f), 0.0f};
    const float upright[4] = {1.0f, 0.0f, 0.0f, 0.0f};
    CHECK(sil_tick(&in, &out) != 0);                   // no attitude: an error, not the plain map
    const getup::Reference& r = getup::kReference;
    for (int k = 0; k < 40; ++k) {
        CHECK_EQ(sil_set_attitude(back), 0);
        CHECK_EQ(sil_tick(&in, &out), 0);
        CHECK_NEAR(out.obs[obs::kOffCmd], policy::isFrozen(obs::kOffCmd) ? policy::kNormMean[obs::kOffCmd] : 0.0f, 0.0);
        CHECK_NEAR(out.obs[obs::kOffCmd + getup::kPhaseCmd],
                   static_cast<float>(k) / static_cast<float>(r.frames), 1e-6);
        for (int j = 0; j < obs::kNumJoints; ++j) {
            float want = r.q[k * r.joints + j] + r.residual * out.action[j];
            want = fminf(fmaxf(want, obs::kJointLo[j]), obs::kJointHi[j]);
            CHECK_EQ(out.goal_ticks[slotOf(j)], obs::angleToSteps(j, want, cal));
        }
    }
    sil_getup_state(st);
    CHECK_EQ(static_cast<int>(st[0]), SIL_GETUP_RUNNING);
    // the servos stay where they are while the goals move on, the torso as the reference has it: limp
    int trip = 0;
    for (int k = 40; k < 1000 && !trip; ++k) {
        CHECK_EQ(sil_set_attitude(back), 0);
        CHECK_EQ(sil_tick(&in, &out), 0);
        sil_getup_state(st);
        if (static_cast<int>(st[0]) != SIL_GETUP_RUNNING) trip = k;
    }
    CHECK(trip > 0);
    CHECK_EQ(static_cast<int>(st[0]), SIL_GETUP_NOT_FOLLOWING);
    for (int b = 0; b < obs::kNumBusJoints; ++b) CHECK_EQ(out.goal_ticks[b], 2048);    // limp
    sil_reset();
    for (int k = 0; k < 3; ++k) {
        CHECK_EQ(sil_set_attitude(upright), 0);
        CHECK_EQ(sil_tick(&in, &out), 0);
        for (int b = 0; b < obs::kNumBusJoints; ++b) CHECK_EQ(out.goal_ticks[b], 2048);
    }
    sil_getup_state(st);
    CHECK_EQ(static_cast<int>(st[0]), SIL_GETUP_REFUSED);

    // another run's residual on the same recording, and the compiled one back after sil_init
    CHECK(sil_set_getup_residual(0.0f) != 0);
    CHECK(sil_set_getup_residual(NAN) != 0);
    const float other = 0.5f * r.residual;
    for (const float residual : {other, r.residual}) {
        if (residual == other) CHECK_EQ(sil_set_getup_residual(other), 0);
        else CHECK_EQ(sil_init(nullptr, nom.c_str(), 0.0f), 0);
        sil_set_shaper(0.0f);
        CHECK_EQ(sil_set_attitude(back), 0);
        CHECK_EQ(sil_tick(&in, &out), 0);
        for (int j = 0; j < obs::kNumJoints; ++j) {
            const float act = fminf(fmaxf(out.action[j], -1.0f), 1.0f);
            const float want = fminf(fmaxf(r.q[j] + residual * act, obs::kJointLo[j]), obs::kJointHi[j]);
            CHECK_EQ(out.goal_ticks[slotOf(j)], obs::angleToSteps(j, want, cal));
        }
    }
    sil_set_shaper(obs::kShaperPoleHz);
}

// -- 9. a build around the walking reference: the goals are the reference plus the residual, on the clock
//       and settings the run was trained with; the start hold, and what the guards do ---------------------
void testWalkref() {
    const std::string nom = g_tmp_prefix + "cal_nominal.json";
    sil_set_walkref(1);
    CHECK_EQ(sil_init(nullptr, nom.c_str(), 0.0f), 0);
    SilSensors in{};
    float pose[walkref::kNumLeg];
    walkref::standPose(pose);
    for (int b = 0; b < obs::kNumBusJoints; ++b) in.pos_ticks[b] = 2048;
    in.up[2] = 1.0f;
    in.cmd[0] = 0.12f;
    if (obs::kNumCmd > 3) in.cmd[3] = 1.0f;
    SilTargets out{};
    float st[20];
    if constexpr (walkref::kFitted) {
        const obs::Calibration cal = nominalCal();
        for (int j = 0; j < obs::kNumJoints; ++j) {
            in.pos_ticks[slotOf(j)] = static_cast<uint16_t>(obs::angleToSteps(j, pose[j], cal));
        }
        siljson::Value v;
        std::string err;
        CHECK(siljson::parse(sil_spec(), v, err));
        CHECK_NEAR(v.get("shaper")->get("pole_hz")->num, walkref::kBootShaperHz, 1e-6);
        CHECK(v.get("walkref") && v.get("walkref")->get("on")->b);
        sil_set_shaper(0.0f);
        const float w = 6.2831853f * obs::kControlDt * obs::kGaitFreqHz;
        for (int k = 0; k < 150; ++k) {
            CHECK_EQ(sil_tick(&in, &out), 0);
            sil_walkref_state(st);
            // the stand command for 1.2 s, then the operator's
            CHECK_NEAR(out.obs[obs::kOffCmd], k < 60 ? 0.0f : 0.12f, 1e-6);
            // the phase from before the tick's advance: 0 on the first tick; coasting to pi/2 at the stand
            float phase = fminf(static_cast<float>(k) * w, walkref::kBootStandPhase);
            if (k > 60) phase = walkref::kBootStandPhase + static_cast<float>(k - 60) * w;
            CHECK_NEAR(out.obs[obs::kOffPhase], sinf(phase), 1e-4);
            for (int j = 0; j < obs::kNumJoints; ++j) {
                float want;
                want = st[8 + j] + walkref::gen::kResScale[j] * fminf(fmaxf(out.action[j], -1.0f), 1.0f);
                want = fminf(fmaxf(want, obs::kJointLo[j]), obs::kJointHi[j]);
                CHECK_EQ(out.goal_ticks[slotOf(j)], obs::angleToSteps(j, want, cal));
            }
        }
        CHECK_EQ(static_cast<int>(st[0]), SIL_WALKREF_RUNNING);
        CHECK(static_cast<int>(st[3]) & walkref::kFlagStepping);
        // lying: the fall guard ends the run after 200 ms, every goal the present position
        in.up[0] = 1.0f;
        in.up[2] = 0.0f;
        for (int k = 0; k < 20; ++k) CHECK_EQ(sil_tick(&in, &out), 0);
        sil_walkref_state(st);
        CHECK_EQ(static_cast<int>(st[0]), SIL_WALKREF_FELL);
        for (int b = 0; b < obs::kNumBusJoints; ++b) CHECK_EQ(out.goal_ticks[b], in.pos_ticks[b]);
        // a reset begins with the hold again
        in.up[0] = 0.0f;
        in.up[2] = 1.0f;
        sil_reset();
        CHECK_EQ(sil_tick(&in, &out), 0);
        CHECK_NEAR(out.obs[obs::kOffCmd], 0.0f, 1e-6);
        // spinning hard at a stand: the flail guard holds the pose it saw, whatever the servos then read
        in.cmd[0] = 0.0f;
        in.gyro[2] = 8.0f;
        int k = 0;
        do {
            CHECK_EQ(sil_tick(&in, &out), 0);
            sil_walkref_state(st);
        } while (static_cast<int>(st[0]) == SIL_WALKREF_RUNNING && ++k < 100);
        CHECK_EQ(static_cast<int>(st[0]), SIL_WALKREF_FLAIL);
        const uint16_t held = in.pos_ticks[slotOf(0)];
        in.pos_ticks[slotOf(0)] = static_cast<uint16_t>(held + 50);
        CHECK_EQ(sil_tick(&in, &out), 0);
        CHECK_EQ(out.goal_ticks[slotOf(0)], held);
    } else {
        CHECK_EQ(sil_tick(&in, &out), 0);              // no reference: nothing changes
        sil_walkref_state(st);
        CHECK_EQ(static_cast<int>(st[3]), 0);
    }
    sil_set_walkref(0);
}

void cleanup() {
    const char* names[] = {"cal_nominal.json", "cal_perturbed.json",
                           "cal_bad.json",     "cal_bus.json", "net.silw",
                           "net.silw.json",    "trunc.silw",
                           "trunc.silw.json"};
    for (const char* n : names) remove((g_tmp_prefix + n).c_str());
}

}  // namespace

// NOLINTNEXTLINE(bugprone-exception-escape): a failed check aborts; nothing here throws on purpose
int main(int argc, char** argv) {
    // ctest runs from the build directory, make from firmware/host; either
    // way the fixtures land beside the binary's working directory.
    if (argc > 1) g_tmp_prefix = std::string(argv[1]) + "/" + g_tmp_prefix;

    // These pin the layers under a get-up's reference; the get-up itself: testGetup, and on the
    // plant sim/sil/test_sil_getup.py. The same for a walk's: testWalkref, sim/sil/test_sil_walk.py.
    sil_set_getup(0);
    sil_set_walkref(0);
    testTickRoundTrip();
    testServoPermutationEndToEnd();
    testExportedWeights();
    testZeroedSmoke();
    testSequencingAndReset();
    testShaping();
    testTrimOnClock();             // needs testExportedWeights' net.silw fixture
    testLimiting();            // the same fixture
    testSpec();
    testBusSlots();
    testErrors();
    testGetup();
    sil_set_getup(0);
    testWalkref();
    cleanup();
    return testutil::report("sil");
}
