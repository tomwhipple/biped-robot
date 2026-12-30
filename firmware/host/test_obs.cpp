// Obs assembler, history ring, gait clock, action/angle/tick maps, IMU maths.
//
// The frames in obs_vectors.h came out of walker_env._obs() itself (see
// tools/gen_obs_spec.py). If anybody reorders the observation in the sim and
// regenerates, this test is what goes red.
#include "../main/asbuilt_cal.h"
#include "../main/cal_guard.h"
#include "../main/cal_store.h"
#include "../main/home_pose.h"
#include "../main/mech_envelope.h"
#include "imu/imu.h"
#include "obs/actuation.h"
#include "obs/assembler.h"
#include <string.h>

#include <initializer_list>

#include "test_util.h"
// <> not "": a policy profile build (POLICY=...) puts its own vectors/
// first on the include path, ahead of this directory.
#include <vectors/obs_vectors.h>

namespace {

constexpr int kNumLegJoints = 12;   // six per leg (the v6 legs)

// Policy index of the joint called `name`, or -1.
int jointIndex(const char* name) {
    for (int j = 0; j < obs::kNumJoints; ++j) {
        if (strcmp(obs::kJointNames[j], name) == 0) return j;
    }
    return -1;
}

// Does the policy drive the arms (the shoulders and elbows after the legs)?
bool drivesArms() { return jointIndex("L_shoulder") >= 0; }

// The servo ID of the policy joint called `name`, or 0 when the policy does
// not drive it.
int servoIdOf(const char* name) {
    const int j = jointIndex(name);
    return j < 0 ? 0 : obs::kServoId[j];
}

void testSpecMatchesVectors() {
    CHECK_EQ(obs::kNumJoints, obs_vectors::kNumJoints);
    CHECK_EQ(obs::kNumCmd, obs_vectors::kNumCmd);
    CHECK_EQ(obs::kFrameDim, obs_vectors::kFrameDim);
    CHECK_EQ(obs::kObsDim, obs::kFrameDim * obs::kHistLen);
    // The joint count is the plant's: six per leg on the v6 robot's legs,
    // hip yaw and ankle roll included, and a run that drives the arms adds
    // the four arm joints (the neck stays held).
    const bool arms = drivesArms();
    CHECK_EQ(obs::kNumJoints, kNumLegJoints + (arms ? 4 : 0));
    CHECK(jointIndex("L_ankle_roll") >= 0);
    CHECK(jointIndex("R_ankle_roll") >= 0);
    for (const char* a : {"L_shoulder", "L_elbow", "R_shoulder", "R_elbow"}) {
        CHECK_EQ(jointIndex(a) >= 0, arms);
    }
    CHECK(jointIndex("neck_yaw") < 0);
    CHECK(obs::kImuObs);
    // action_map "full" is the only map actionToAngles implements (the
    // generator and the exporter both refuse anything else).
    CHECK(strcmp(obs::kActionMap, "full") == 0);
}

void testServoIdMapIsAPermutation() {
    // The bus IDs vs. the sim's action order: the v6 legs as assembled
    // (2026-10-23, ID_BY_ROLE in tools/gen_obs_spec.py and obs/bus_map.h) --
    // the left leg carries 9 / 51 / 2 / 3 / 4, the right 10 / 52 / 6 / 7 / 8.
    bool seen[256] = {};
    for (int i = 0; i < obs::kNumJoints; ++i) {
        const uint8_t id = obs::kServoId[i];
        CHECK(id >= 1 && id <= 253);
        CHECK(!seen[id]);
        seen[id] = true;
    }
    // The sim's action order: left leg then right, proximal to distal, hip
    // yaw first.
    CHECK(strcmp(obs::kJointNames[0], "L_hip_yaw") == 0);
    // The arms, when the policy drives them, come after both legs.
    CHECK(strcmp(obs::kJointNames[kNumLegJoints / 2], "R_hip_yaw") == 0);
    CHECK_EQ(servoIdOf("L_hip_yaw"), 9);
    CHECK_EQ(servoIdOf("L_hip_roll"), 51);    // STS3250
    CHECK_EQ(servoIdOf("L_hip_pitch"), 2);
    CHECK_EQ(servoIdOf("L_knee"), 3);
    CHECK_EQ(servoIdOf("L_ankle"), 4);
    CHECK_EQ(servoIdOf("R_hip_yaw"), 10);
    CHECK_EQ(servoIdOf("R_hip_roll"), 52);    // STS3250
    CHECK_EQ(servoIdOf("R_hip_pitch"), 6);
    CHECK_EQ(servoIdOf("R_knee"), 7);
    CHECK_EQ(servoIdOf("R_ankle"), 8);
    CHECK_EQ(servoIdOf("L_ankle_roll"), 12);
    CHECK_EQ(servoIdOf("R_ankle_roll"), 11);
    // The arms (0: a legs policy does not drive them).
    const bool arms = drivesArms();
    CHECK_EQ(servoIdOf("R_shoulder"), arms ? 14 : 0);
    CHECK_EQ(servoIdOf("R_elbow"), arms ? 15 : 0);
    CHECK_EQ(servoIdOf("L_shoulder"), arms ? 16 : 0);
    CHECK_EQ(servoIdOf("L_elbow"), arms ? 17 : 0);
}

void testFramesMatchTheSim() {
    for (size_t c = 0; c < obs_vectors::kNumCases; ++c) {
        const auto& k = obs_vectors::kCases[c];
        obs::Inputs in{};
        for (int i = 0; i < obs::kNumJoints; ++i) {
            in.q[i] = k.q[i];
            in.dq[i] = k.dq[i];
            in.prev_action[i] = k.prev_action[i];
        }
        for (int i = 0; i < 3; ++i) {
            in.up[i] = k.up[i];
            in.gyro[i] = k.gyro[i];
        }
        for (int i = 0; i < obs::kNumCmd; ++i) in.cmd[i] = k.cmd[i];
        in.phase = k.phase;

        float frame[obs::kFrameDim];
        obs::assembleFrame(in, frame);
        for (int i = 0; i < obs::kFrameDim; ++i) {
            CHECK_NEAR(frame[i], k.frame[i], 1e-6);
        }
        // The two channels the robot cannot sense are zero, on purpose.
        CHECK_EQ(frame[obs::kOffLinVel + 0] == 0.0f, true);
        CHECK_EQ(frame[obs::kOffHeight] == 0.0f, true);
    }
}

void testHistoryOrdering() {
    // walker_env: obs at tick t is [f_t, f_{t-1}, f_{t-2}], and the ring is
    // pushed AFTER the policy has been fed.
    float f[3][obs::kFrameDim];
    for (int k = 0; k < 3; ++k) {
        for (int i = 0; i < obs::kFrameDim; ++i) {
            f[k][i] = static_cast<float>(k * 1000 + i);
        }
    }
    obs::History h;
    h.fill(f[0]);                       // reset semantics: all slots = f0
    float o[obs::kObsDim];
    h.build(f[0], o);
    for (int k = 0; k < obs::kHistLen; ++k) {
        CHECK_NEAR(o[k * obs::kFrameDim + 5], f[0][5], 0.0);
    }
    h.push(f[0]);

    h.build(f[1], o);
    CHECK_NEAR(o[5], f[1][5], 0.0);
    CHECK_NEAR(o[obs::kFrameDim + 5], f[0][5], 0.0);
    CHECK_NEAR(o[2 * obs::kFrameDim + 5], f[0][5], 0.0);
    h.push(f[1]);

    h.build(f[2], o);
    CHECK_NEAR(o[5], f[2][5], 0.0);
    CHECK_NEAR(o[obs::kFrameDim + 5], f[1][5], 0.0);
    CHECK_NEAR(o[2 * obs::kFrameDim + 5], f[0][5], 0.0);
}

void testGaitClockWraps() {
    // (phase + 2*pi*dt*f + pi) % (2*pi) - pi, i.e. always in (-pi, pi].
    obs::GaitClock clk(1.5f);
    clk.setPhase(3.0f);
    for (int i = 0; i < 500; ++i) {
        clk.advance(0.02f);
        CHECK(clk.phase() >= -3.14159266f && clk.phase() <= 3.14159266f);
    }
    // One full cycle at 1.5 Hz is 1/1.5 s; after that the phase returns.
    obs::GaitClock c2(1.5f);
    c2.setPhase(0.0f);
    for (int i = 0; i < 100; ++i) c2.advance(1.0f / 150.0f);   // exactly 1 rev
    CHECK_NEAR(c2.phase(), 0.0, 1e-3);
    // The default clock is the policy's own (obs_spec.h, per run); a slower one
    // takes a proportionally smaller phase step.
    obs::GaitClock c3;
    c3.advance(0.02f);
    CHECK_NEAR(c3.phase(), 2.0f * 3.14159265f * 0.02f * obs::kGaitFreqHz, 1e-5);
    obs::GaitClock c4(1.0f);
    c4.advance(0.02f);
    CHECK_NEAR(c4.phase(), 2.0f * 3.14159265f * 0.02f, 1e-5);
}

// Coast: the trained rate until the stand phase, then held exactly there --
// never a jump, never a slower step than training's (the policy only ever
// sees running-clock frames, then a constant phase).
void testGaitClockCoast() {
    const float pi = 3.14159265f;
    const float step = 2.0f * pi * 0.02f * 1.5f;
    obs::GaitClock c(1.5f);
    c.setPhase(0.2f);
    int held_at = -1;
    float prev = c.phase();
    for (int i = 0; i < 100; ++i) {
        const bool held = c.coastTo(0.02f, pi);
        float d = c.phase() - prev;
        if (d < -pi) d += 2.0f * pi;
        CHECK(d >= -1e-6f && d <= step + 1e-5f);      // forward, at most one trained step
        if (held && held_at < 0) held_at = i;
        if (held_at >= 0) CHECK_NEAR(c.phase(), -pi, 1e-6);   // pi wraps to -pi, exactly
        prev = c.phase();
    }
    // 0.2 -> pi is (pi - 0.2) / step ticks away
    CHECK(held_at >= 0 && held_at <= static_cast<int>((pi - 0.2f) / step) + 1);
    // Already past the target: it goes round (forward only), not back.
    obs::GaitClock c2(1.5f);
    c2.setPhase(-1.0f);
    CHECK(!c2.coastTo(0.02f, -1.2f));
    CHECK(c2.phase() > -1.0f);
    // Sitting on the target: held, no motion.
    obs::GaitClock c3(1.5f);
    c3.setPhase(1.0f);
    CHECK(c3.coastTo(0.02f, 1.0f));
    CHECK_NEAR(c3.phase(), 1.0, 1e-6);
    // A hair past the target (float rounding): held, not sent round a cycle.
    obs::GaitClock c4(1.5f);
    c4.setPhase(1.0f + 2e-6f);
    CHECK(c4.coastTo(0.02f, 1.0f));
    CHECK_NEAR(c4.phase(), 1.0, 1e-6);
}

// tickGaitClock: the one clock rule ctrl_task and the SIL share.
void testTickGaitClock() {
    float stand[obs::kNumCmd], walk[obs::kNumCmd];
    for (int i = 0; i < obs::kNumCmd; ++i) stand[i] = walk[i] = 0.0f;
    if (obs::kNumCmd > 3) stand[3] = walk[3] = 1.0f;
    walk[0] = 0.3f;
    CHECK(obs::plainStand(stand));
    CHECK(!obs::plainStand(walk));
    float liftc[obs::kNumCmd];
    memcpy(liftc, stand, sizeof liftc);
    if (obs::kNumCmd > 4) {
        liftc[4] = 0.6f;
        CHECK(!obs::plainStand(liftc));
    }
    // The stand band (obs::kStandBand, sim/cmd_kernel.py): 0.05 unless the run's obs_spec.h
    // carries its own (a --cmd-volume run: 0.0005). A slow command inside 0.05 is a stand under
    // the legacy band and a walk under the volume's; the zero command is the stand under both.
#ifndef OBS_STAND_BAND
    CHECK(obs::kStandBand == 0.05f);
#endif
    float slow[obs::kNumCmd];
    memcpy(slow, stand, sizeof slow);
    slow[0] = 0.03f;
    CHECK(obs::plainStand(slow, 0.05f));
    CHECK(!obs::plainStand(slow, 0.0005f));
    CHECK(obs::plainStand(stand, 0.0005f));
    CHECK(obs::plainStand(slow) == (0.03f <= obs::kStandBand));
    // Under a locomotion command every mode advances like the speed clock.
    for (auto m : {obs::StandClock::kRun, obs::StandClock::kFreeze, obs::StandClock::kCoast}) {
        obs::GaitClock a(1.5f), ref(1.5f);
        obs::tickGaitClock(a, walk, m, 0.0f);
        ref.advanceSpeedClock(obs::kControlDt, 0.3f);
        CHECK_NEAR(a.phase(), ref.phase(), 0.0);
    }
    // At a plain stand: a freeze-trained run always holds; any other follows
    // the mode.
    obs::GaitClock r(1.5f), f(1.5f), k(1.5f);
    r.setPhase(0.5f); f.setPhase(0.5f); k.setPhase(0.5f);
    for (int i = 0; i < 200; ++i) {
        obs::tickGaitClock(r, stand, obs::StandClock::kRun, 2.0f);
        obs::tickGaitClock(f, stand, obs::StandClock::kFreeze, 2.0f);
        obs::tickGaitClock(k, stand, obs::StandClock::kCoast, 2.0f);
    }
    CHECK_NEAR(f.phase(), 0.5, 0.0);
    if (obs::kClockStandFreeze) {
        CHECK_NEAR(r.phase(), 0.5, 0.0);
        CHECK_NEAR(k.phase(), 0.5, 0.0);
    } else {
        obs::GaitClock ref(1.5f);
        ref.setPhase(0.5f);
        for (int i = 0; i < 200; ++i) ref.advance(obs::kControlDt);
        CHECK_NEAR(r.phase(), ref.phase(), 1e-5);
        CHECK_NEAR(k.phase(), 2.0, 1e-6);
    }
}

void testActionToAngles() {
    // action_map "full": action 0 is the standing pose, +-1 the joint limits.
    float action[obs::kNumJoints], angle[obs::kNumJoints];
    for (int i = 0; i < obs::kNumJoints; ++i) action[i] = 0.0f;
    obs::actionToAngles(action, angle);
    for (int i = 0; i < obs::kNumJoints; ++i) {
        CHECK_NEAR(angle[i], obs::kJointDefault[i], 1e-6);
    }
    for (int i = 0; i < obs::kNumJoints; ++i) action[i] = 1.0f;
    obs::actionToAngles(action, angle);
    for (int i = 0; i < obs::kNumJoints; ++i) {
        CHECK_NEAR(angle[i], obs::kJointHi[i], 1e-6);
    }
    for (int i = 0; i < obs::kNumJoints; ++i) action[i] = -1.0f;
    obs::actionToAngles(action, angle);
    for (int i = 0; i < obs::kNumJoints; ++i) {
        CHECK_NEAR(angle[i], obs::kJointLo[i], 1e-6);
    }
    // Out-of-range actions are clamped, not extrapolated past the mechanism.
    for (int i = 0; i < obs::kNumJoints; ++i) action[i] = 5.0f;
    obs::actionToAngles(action, angle);
    for (int i = 0; i < obs::kNumJoints; ++i) {
        CHECK_NEAR(angle[i], obs::kJointHi[i], 1e-6);
    }
    // Round trip through the inverse.
    const float probe[] = {-1.0f, -0.5f, 0.0f, 0.25f, 0.9f};
    for (float a : probe) {
        for (int i = 0; i < obs::kNumJoints; ++i) action[i] = a;
        obs::actionToAngles(action, angle);
        float back[obs::kNumJoints];
        obs::anglesToAction(angle, back);
        for (int i = 0; i < obs::kNumJoints; ++i) CHECK_NEAR(back[i], a, 1e-5);
    }
}

void testAngleToSteps() {
    obs::Calibration cal;
    CHECK_EQ(obs::angleToSteps(0, 0.0f, cal), 2048);
    // 45 deg is an eighth of 4096 ticks. Joint 0 (hip yaw) travels exactly
    // +-45 deg, so a commanded quarter turn clamps to the same tick.
    CHECK_EQ(obs::angleToSteps(0, obs::kJointHi[0], cal), 2048 + 512);
    const float quarter = 1.5707963f;
    CHECK_EQ(obs::angleToSteps(0, quarter, cal), 2048 + 512);
    // Direction and zero offset are honoured -- on the policy joint's BUS
    // row (the calibration is bus-indexed, obs/bus_map.h).
    cal.dir[obs::policyToBus(3)] = -1;
    cal.zero_steps[obs::policyToBus(3)] = 1900;
    const float a = -0.5f;
    const int32_t s = obs::angleToSteps(3, a, cal);
    CHECK_NEAR(obs::stepsToAngle(3, s, cal), a, 2e-3);
    CHECK(s > 1900);                            // negative angle, inverted dir
}

void testBusAngleToStepsRaw() {
    obs::Calibration cal;
    const int b0 = obs::policyToBus(0), b3 = obs::policyToBus(3);
    // Inside the policy range the bus map and the policy map agree exactly.
    CHECK_EQ(obs::busAngleToStepsRaw(b0, 0.0f, cal),
             obs::angleToSteps(0, 0.0f, cal));
    CHECK_EQ(obs::busAngleToStepsRaw(b0, obs::kJointHi[0], cal),
             obs::angleToSteps(0, obs::kJointHi[0], cal));
    // Past the policy range: angleToSteps clamps (SIL-pinned act-path
    // behavior), the bus map converts through -- the bench envelope clamp
    // (main/mech_envelope.h) depends on this.
    // DERIVED from kJointHi, not hard-coded: this was 0.5f, picked when the
    // knee policy range stopped at +5 deg. Opening it to the measured +-95 on
    // 2026-08-06 put 0.5f rad INSIDE the range, so nothing clamped and the
    // check silently inverted. Anything past the limit exercises the clamp.
    const float hyper = obs::kJointHi[3] + 0.4f;
    CHECK_EQ(obs::angleToSteps(3, hyper, cal),
             obs::busAngleToStepsRaw(b3, obs::kJointHi[3], cal));
    const int32_t r = obs::busAngleToStepsRaw(b3, hyper, cal);
    CHECK(r != obs::angleToSteps(3, hyper, cal));
    CHECK_NEAR(obs::stepsToAngle(3, r, cal), hyper, 2e-3);
    CHECK_NEAR(obs::busStepsToAngle(b3, r, cal), hyper, 2e-3);
    // Encoder-domain guard still applies.
    CHECK_EQ(obs::busAngleToStepsRaw(b0, 100.0f, cal), 4095);
    CHECK_EQ(obs::busAngleToStepsRaw(b0, -100.0f, cal), 0);
    // A bus joint no policy drives converts through its own row.
    constexpr int neck = obs::busIndexOfId(13);
    static_assert(neck >= 0, "servo 13 (neck) is on the bus");
    CHECK(obs::busToPolicy(neck) < 0);
    cal.zero_steps[neck] = 1000;
    cal.dir[neck] = -1;
    CHECK_EQ(obs::busAngleToStepsRaw(neck, 0.0f, cal), 1000);
    CHECK(obs::busAngleToStepsRaw(neck, 0.5f, cal) < 1000);
}

// The home pose (main/home_pose.h, #368): `home` drives each fitted servo to
// its home angle in the plant's frame. The legs and the neck stay at their
// calibrated zero; the elbows fold to -100 deg. The `cal set` rows in
// docs/servo-map.md 3.2 put the home pose on tick 2048, where the arms were
// `middle`d, so moving the arms' zero to the plant's 0 leaves home where it was.
void testHomePose() {
    obs::Calibration cal;
    for (int b = 0; b < obs::kNumBusJoints; ++b) {
        cal.zero_steps[b] = 1500 + 61 * b;           // arbitrary, distinct
        cal.dir[b] = static_cast<int8_t>((b % 3) ? 1 : -1);
    }
    const int r_sh = obs::busIndexOfName("R_shoulder"),
              r_el = obs::busIndexOfName("R_elbow"),
              l_sh = obs::busIndexOfName("L_shoulder"),
              l_el = obs::busIndexOfName("L_elbow");
    CHECK(r_sh >= 0 && r_el >= 0 && l_sh >= 0 && l_el >= 0);
    // The legs and the neck: home IS the calibrated zero, as before.
    for (int b = 0; b < obs::kNumBusJoints; ++b) {
        if (b == r_sh || b == r_el || b == l_sh || b == l_el) continue;
        CHECK_EQ(robot::kHomeDeg[b], 0.0f);
        CHECK_EQ(robot::homeSteps(b, cal), cal.zero_steps[b]);
        CHECK_EQ(robot::zeroFromHomeTicks(b, 1234, cal.dir[b]), 1234);
    }
    // The elbows: -100 deg, the fold stop, under either sign.
    CHECK_EQ(robot::kHomeDeg[r_el], -100.0f);
    CHECK_EQ(robot::kHomeDeg[l_el], -100.0f);
    CHECK_EQ(robot::homeOffsetSteps(r_el, +1), -1138);
    CHECK_EQ(robot::homeOffsetSteps(l_el, -1), +1138);
    // docs/servo-map.md 3.2's plant-frame rows: home lands on 2048.
    struct Row { int b; int32_t zero; int dir; };
    const Row rows[] = {
        {r_el, 3186, +1}, {l_el, 910, -1},     // measured fold: -100
        {r_sh, 1877, -1}, {l_sh, 2219, +1},    // ESTIMATED home: -15
    };
    for (const Row& r : rows) {
        cal.zero_steps[r.b] = r.zero;
        cal.dir[r.b] = static_cast<int8_t>(r.dir);
        CHECK_EQ(robot::homeSteps(r.b, cal), 2048);
        CHECK_EQ(robot::zeroFromHomeTicks(r.b, 2048, r.dir), r.zero);
        CHECK_NEAR(obs::busStepsToAngle(r.b, 2048, cal), robot::homeRad(r.b),
                   1e-3);
    }
    CHECK_NEAR(obs::busStepsToAngle(r_el, 2048, cal), -100.0f * robot::kDeg, 1e-3);
    // The elbow envelope in the plant's frame: -100 (home, the fold stop) ..
    // +79 (the encoder end from home), the bench's 0 .. +179.
    CHECK_EQ(robot::kMechLo[r_el], -100.0f * robot::kDeg);
    CHECK_EQ(robot::kMechHi[r_el], 79.0f * robot::kDeg);
    CHECK_EQ(robot::kMechLo[l_el], robot::kMechLo[r_el]);
    CHECK_EQ(robot::kMechHi[l_el], robot::kMechHi[r_el]);
    CHECK_EQ(obs::busAngleToStepsRaw(r_el, robot::kMechLo[r_el], cal), 2048);
    CHECK_EQ(obs::busAngleToStepsRaw(r_el, robot::kMechHi[r_el], cal), 4085);
    CHECK_EQ(obs::busAngleToStepsRaw(l_el, robot::kMechLo[l_el], cal), 2048);
    CHECK_EQ(obs::busAngleToStepsRaw(l_el, robot::kMechHi[l_el], cal), 11);
    // Every home angle is inside its envelope row.
    for (int b = 0; b < obs::kNumBusJoints; ++b) {
        CHECK(robot::homeRad(b) >= robot::kMechLo[b]);
        CHECK(robot::homeRad(b) <= robot::kMechHi[b]);
    }
    // A policy that drives the arms commands them in the same frame: its
    // range sits inside the envelope (mech_envelope.h asserts it at compile
    // time; profile v6ar is the build that has arm joints).
    for (int j = 0; j < obs::kNumJoints; ++j) {
        const int b = obs::policyToBus(j);
        CHECK(robot::kMechLo[b] <= obs::kJointLo[j]);
        CHECK(robot::kMechHi[b] >= obs::kJointHi[j]);
    }
}

// The calibration guards (main/cal_guard.h, #454): the `cal` forms, `home` and
// `run` against a hip-yaw servo turned half round (torso v9).
void testCalGuard() {
    const auto fits = [](const char* joint, int32_t zero, int dir) {
        int32_t lo = 0, hi = 0;
        return robot::envelopeOnEncoder(obs::busIndexOfName(joint), zero, dir, lo, hi);
    };
    const int l_yaw = obs::busIndexOfName("L_hip_yaw");
    int32_t lo = 0, hi = 0;
    // The robot's zero, 2153, and the same horn read after the half turn, 105:
    // +-45 deg is +-512 ticks.
    CHECK(robot::envelopeOnEncoder(l_yaw, 2153, +1, lo, hi));
    CHECK_EQ(lo, 1641);
    CHECK_EQ(hi, 2665);
    CHECK(!robot::envelopeOnEncoder(l_yaw, 105, +1, lo, hi));
    CHECK_EQ(lo, -407);
    CHECK_EQ(hi, 617);
    CHECK(fits("R_hip_yaw", 2184, +1) && !fits("R_hip_yaw", 136, +1));
    // The edges, and the other side of the seam.
    CHECK(fits("L_hip_yaw", 512, +1) && !fits("L_hip_yaw", 511, +1));
    CHECK(fits("L_hip_yaw", 4095 - 512, +1) && !fits("L_hip_yaw", 4095 - 511, +1));
    // An asymmetric envelope follows the direction sign: the knee, -130 .. +5.
    CHECK(fits("L_knee", 100, -1) && !fits("L_knee", 100, +1));

    // Every zero in docs/servo-map.md 3.2, and a re-centred servo, passes.
    struct Row { const char* joint; int32_t zero; int dir; };
    const Row robot_rows[] = {
        {"L_hip_yaw", 2153, +1},   {"R_hip_yaw", 2184, +1},
        {"L_hip_roll", 1991, -1},  {"R_hip_roll", 2082, -1},
        {"L_hip_pitch", 2058, +1}, {"R_hip_pitch", 1997, +1},
        {"L_knee", 1977, -1},      {"R_knee", 2125, -1},
        {"L_ankle", 2091, +1},     {"R_ankle", 2045, +1},
        {"L_ankle_roll", 1997, +1}, {"R_ankle_roll", 2108, +1},
        {"neck_yaw", 2048, +1},
        // the arms are not judged: the shoulder's envelope is +-360 deg
        {"R_shoulder", 1877, -1},  {"L_shoulder", 2219, +1},
        {"R_elbow", 3186, +1},     {"L_elbow", 910, -1},
    };
    for (const Row& r : robot_rows) {
        CHECK(fits(r.joint, r.zero, r.dir));
        CHECK(fits(r.joint, 2048, r.dir));
    }

    // `home`, from the stand: with the zero not re-latched (2153, reading 105)
    // or latched beside the seam and read across it (105, reading 4087).
    CHECK(!robot::homeMovePlausible(l_yaw, 105, 2153));
    CHECK(!robot::homeMovePlausible(l_yaw, 4087, 105));
    CHECK(robot::homeMovePlausible(l_yaw, 2153, 2153));
    CHECK_EQ(robot::homeMoveLimitTicks(l_yaw), 1024);          // 45 + 45 deg
    CHECK(robot::homeMovePlausible(l_yaw, 2153 + 1024, 2153));
    CHECK(!robot::homeMovePlausible(l_yaw, 2153 + 1025, 2153));
    CHECK(!robot::homeMovePlausible(l_yaw, 2153 - 1025, 2153));
    // No leg or neck joint is let through half a turn off, even 25 deg from
    // the stand; and every travel measured on the robot (2026-11-02, limp and
    // far outside the envelope) still homes.
    for (int b = 0; b < obs::kNumBusJoints; ++b) {
        const bool judged = !robot::isArmBusJoint(b);
        CHECK_EQ(!robot::homeMovePlausible(b, 2048 - 284, 0), judged);
    }
    const struct { const char* joint; float deg; } travel[] = {
        {"L_hip_yaw", 86.7f},    {"R_hip_yaw", -86.7f}, {"L_hip_roll", 57.7f},
        {"R_hip_roll", -57.7f},  {"L_hip_pitch", -125.1f}, {"L_hip_pitch", 104.8f},
        {"L_knee", -130.4f},     {"L_knee", 93.8f},     {"L_ankle", 78.0f},
        {"R_ankle", -78.0f},     {"L_ankle_roll", 46.0f}, {"neck_yaw", 90.0f},
    };
    for (const auto& t : travel) {
        const auto d = static_cast<int32_t>(t.deg * robot::kDeg * robot::kTicksPerRad);
        CHECK(robot::homeMovePlausible(obs::busIndexOfName(t.joint), 2048 + d, 2048));
    }
    // The elbow's unfold from fully open is 179 deg: not judged.
    CHECK(robot::homeMovePlausible(obs::busIndexOfName("R_elbow"), 4085, 2048));

    // The whole calibration, as `cal load`, `cal migrate`, the boot, `home` and
    // `run` judge it. The robot's own passes, and at the stand (every joint at
    // its home tick) no joint is refused.
    const int r_yaw = obs::busIndexOfName("R_hip_yaw");
    obs::Calibration good;
    for (const Row& r : robot_rows) {
        const int b = obs::busIndexOfName(r.joint);
        good.zero_steps[b] = r.zero;
        good.dir[b] = static_cast<int8_t>(r.dir);
        good.fitted[b] = 1;
    }
    CHECK_EQ(robot::calSeamFaults(good), 0);
    CHECK_EQ(robot::calSeamFaults(obs::Calibration()), 0);     // `cal reset`
    for (int b = 0; b < obs::kNumBusJoints; ++b) {
        CHECK(robot::calReadingFits(b, good, robot::homeSteps(b, good)));
    }
    // Horns left on the carriers, the old zeros kept: no row is wrong by
    // itself, and `run` refuses on what the two yaws read, 105 and 136.
    CHECK(!robot::calReadingFits(l_yaw, good, 105));
    CHECK(!robot::calReadingFits(r_yaw, good, 136));
    // Zeroed there: the two yaws, and only they, cross the seam, though each
    // reads exactly its zero.
    obs::Calibration turned = good;
    turned.zero_steps[l_yaw] = 105;
    turned.zero_steps[r_yaw] = 136;
    CHECK_EQ(robot::calSeamFaults(turned), 2);
    for (int b = 0; b < obs::kNumBusJoints; ++b) {
        CHECK_EQ(robot::calAcrossSeam(b, turned), b == l_yaw || b == r_yaw);
    }
    CHECK(robot::calReadingFits(l_yaw, turned, 105));
    // `cal migrate` and the boot migrations keep such rows as stored, and the
    // check names them afterwards (a v3 blob here).
    robot::CalBlob v3{};
    robot::calPack(turned, v3);
    v3.version = 3;
    v3.crc = robot::calCrc32(&v3, sizeof v3 - sizeof v3.crc);
    obs::Calibration migrated;
    CHECK(robot::calUnpackV3(v3, migrated));
    CHECK_EQ(migrated.zero_steps[l_yaw], 105);
    CHECK_EQ(migrated.zero_steps[r_yaw], 136);
    CHECK_EQ(robot::calSeamFaults(migrated), 2);
    // An unfitted joint is driven by nothing, so it is not judged.
    turned.fitted[l_yaw] = 0;
    CHECK_EQ(robot::calSeamFaults(turned), 1);
    CHECK(robot::calReadingFits(l_yaw, turned, 4095));
    // `cal dir`: the flip alone can send a range across the seam.
    const int l_knee = obs::busIndexOfName("L_knee");
    obs::Calibration flip = good;
    flip.zero_steps[l_knee] = 100;
    CHECK_EQ(robot::calSeamFaults(flip), 0);
    flip.dir[l_knee] = +1;
    CHECK_EQ(robot::calSeamFaults(flip), 1);
}

// The bus joint set (obs/bus_map.h) against the generated policy spec: the
// map the telemetry block, the SIL arrays and the calibration all index by.
void testBusMap() {
    CHECK_EQ(obs::kNumBusJoints, 17);
    for (int b = 0; b < obs::kNumBusJoints; ++b) {
        CHECK_EQ(obs::busIndexOfId(obs::kBusServoId[b]), b);
        CHECK_EQ(obs::busIndexOfName(obs::kBusJointNames[b]), b);
        CHECK(obs::kBusPort[b] == 'A' || obs::kBusPort[b] == 'B');
    }
    CHECK_EQ(obs::busIndexOfId(0), -1);
    CHECK_EQ(obs::busIndexOfId(18), -1);
    CHECK_EQ(obs::busIndexOfId(1), -1);   // the old R_hip_roll ID: not on the bus
    CHECK_EQ(obs::busIndexOfName("no_such_joint"), -1);
    // Every policy joint is a bus joint with the same name and servo, and
    // the two maps are inverse on the policy's joints.
    int driven = 0;
    for (int j = 0; j < obs::kNumJoints; ++j) {
        const int b = obs::policyToBus(j);
        if (b < 0 || b >= obs::kNumBusJoints) {
            CHECK(false);
            continue;
        }
        CHECK_EQ(obs::kBusServoId[b], obs::kServoId[j]);
        CHECK(strcmp(obs::kBusJointNames[b], obs::kJointNames[j]) == 0);
        CHECK_EQ(obs::busToPolicy(b), j);
    }
    for (int b = 0; b < obs::kNumBusJoints; ++b) {
        if (obs::busToPolicy(b) >= 0) ++driven;
    }
    CHECK_EQ(driven, obs::kNumJoints);
    // The as-assembled map (docs/servo-map.md 2.1).
    CHECK(strcmp(obs::kBusJointNames[obs::busIndexOfId(9)], "L_hip_yaw") == 0);
    CHECK(strcmp(obs::kBusJointNames[obs::busIndexOfId(52)], "R_hip_roll") == 0);
    CHECK(strcmp(obs::kBusJointNames[obs::busIndexOfId(51)], "L_hip_roll") == 0);
    CHECK(strcmp(obs::kBusJointNames[obs::busIndexOfId(11)], "R_ankle_roll") == 0);
    CHECK(strcmp(obs::kBusJointNames[obs::busIndexOfId(13)], "neck_yaw") == 0);
    CHECK(strcmp(obs::kBusJointNames[obs::busIndexOfId(17)], "L_elbow") == 0);

    // The deployed run's servo tables: every servo of its plant is a policy
    // joint or a held one, each on the bus, and no held servo is driven.
    CHECK_EQ(obs::kNumPlantServos, obs::kNumJoints + obs::kNumHeld);
    for (int i = 0; i < obs::kNumPlantServos; ++i) {
        const int b = obs::busIndexOfId(obs::kPlantServoId[i]);
        CHECK(b >= 0);
        if (b < 0) continue;
        CHECK((obs::busToPolicy(b) >= 0) != (obs::heldIndexOfBus(b) >= 0));
        CHECK(obs::kServoKpScale[i] >= 1.0f);
    }
    // cppcheck-suppress knownConditionTrueFalse -- 0 for a prototype run
    for (int h = 0; h < obs::kNumHeld; ++h) {
        const int b = obs::busIndexOfId(obs::kHeldServoId[h]);
        CHECK(b >= 0 && obs::busToPolicy(b) < 0);
    }
}

void testVelocityEstimator() {
    obs::VelocityEstimator est(1.0f);           // raw difference
    float q[obs::kNumJoints] = {}, v[obs::kNumJoints];
    est.reset(q);
    for (int i = 0; i < obs::kNumJoints; ++i) q[i] = 0.02f;
    est.update(q, 0.02f, v);
    for (int i = 0; i < obs::kNumJoints; ++i) CHECK_NEAR(v[i], 1.0, 1e-5);

    obs::Calibration cal;
    // 4096 steps/s is exactly one revolution per second.
    CHECK_NEAR(obs::stepsPerSecToRadPerSec(0, 4096, cal), 6.2831853, 1e-4);
}

// The IMU calibration blob is a SEPARATE NVS record from the servo one, and
// it has to round-trip exactly: an uncalibrated gyro bias parks the attitude
// estimate ~64 degrees off (cal_store.h), so a blob that silently fails to
// load is not a small problem.
void testImuCalBlob() {
    const float bias[3] = {-0.45349f, 0.06721f, -0.00259f};
    const float mount[4] = {0.70710678f, 0.0f, 0.70710678f, 0.0f};

    robot::ImuCalBlob blob{};
    robot::imuCalPack(bias, mount, blob);
    CHECK(blob.magic == robot::kImuCalMagic);
    CHECK(blob.version == robot::kImuCalVersion);

    float b[3] = {0}, m[4] = {0};
    CHECK(robot::imuCalUnpack(blob, b, m));
    for (int i = 0; i < 3; ++i) CHECK_NEAR(b[i], bias[i], 1e-9);
    for (int i = 0; i < 4; ++i) CHECK_NEAR(m[i], mount[i], 1e-9);

    // A flipped bit anywhere must fail the CRC rather than load a plausible-
    // looking wrong calibration.
    robot::ImuCalBlob bad = blob;
    bad.gyro_bias[0] = 99.0f;
    CHECK(!robot::imuCalUnpack(bad, b, m));

    bad = blob;
    bad.magic ^= 1u;
    CHECK(!robot::imuCalUnpack(bad, b, m));

    // A zero quaternion passes CRC but is not a rotation -- reject it rather
    // than normalise it into something plausible.
    robot::ImuCalBlob zero{};
    const float nomount[4] = {0.0f, 0.0f, 0.0f, 0.0f};
    robot::imuCalPack(bias, nomount, zero);
    CHECK(!robot::imuCalUnpack(zero, b, m));
}

void testImuMaths() {
    // Level: the torso z-axis is world +z.
    float up[3];
    imu::upFromQuaternion(1.0f, 0.0f, 0.0f, 0.0f, up);
    CHECK_NEAR(up[0], 0.0, 1e-6);
    CHECK_NEAR(up[1], 0.0, 1e-6);
    CHECK_NEAR(up[2], 1.0, 1e-6);

    // 90 deg pitch about +y tips the body z-axis onto world +x.
    const float s = 0.70710678f;
    imu::upFromQuaternion(s, 0.0f, s, 0.0f, up);
    CHECK_NEAR(up[0], 1.0, 1e-5);
    CHECK_NEAR(up[2], 0.0, 1e-5);

    // The mounting rotation is the firmware twin of walker_env's imu_R @ up.
    imu::Mount m;                      // identity
    const float in[3] = {0.1f, -0.2f, 0.97f};
    float out[3];
    imu::applyMount(m, in, out);
    for (int i = 0; i < 3; ++i) CHECK_NEAR(out[i], in[i], 1e-6);

    m.w = s; m.z = s;                  // +90 deg about z
    imu::applyMount(m, in, out);
    CHECK_NEAR(out[0], 0.2, 1e-5);
    CHECK_NEAR(out[1], 0.1, 1e-5);
    CHECK_NEAR(out[2], 0.97, 1e-5);

    imu::StubImu stub;
    imu::Sample smp{};
    CHECK(stub.init());
    CHECK(stub.read(smp));
    CHECK(smp.valid);
    CHECK_NEAR(smp.up[2], 1.0, 1e-6);
}

}  // namespace

// -- calibration persistence + the steps clamp -----------------------------
// The blob format is plain data, so it is testable here even though the NVS
// side of cal_store only compiles under ESP-IDF.
void testCalBlob() {
    // v4: bus-indexed, every servo on the bus, with the fitted set, every
    // row in the plant's frame.
    obs::Calibration cal;
    for (int b = 0; b < obs::kNumBusJoints; ++b) {
        cal.zero_steps[b] = 1000 + b * 37;
        cal.dir[b] = (b % 3 == 0) ? -1 : 1;
        cal.fitted[b] = b < 10 ? 1 : 0;              // the prototype
    }
    robot::CalBlob blob{};
    robot::calPack(cal, blob);
    CHECK_EQ(blob.version, 4);
    CHECK_EQ(blob.joints, obs::kNumBusJoints);

    obs::Calibration back;
    CHECK(robot::calUnpack(blob, back));   // round-trip unpack succeeds
    for (int b = 0; b < obs::kNumBusJoints; ++b) {
        CHECK(back.zero_steps[b] == cal.zero_steps[b]);   // zero survives
        CHECK(back.dir[b] == cal.dir[b]);                 // dir survives
        CHECK(back.fitted[b] == cal.fitted[b]);           // fitted survives
    }

    // Every rejection path must leave the destination untouched, so a bad
    // blob falls back to defaults instead of half-applying.
    obs::Calibration guard;
    const int32_t sentinel = guard.zero_steps[0];

    robot::CalBlob bad = blob;
    bad.crc ^= 0xFFu;
    CHECK(!robot::calUnpack(bad, guard));   // corrupt CRC rejected
    CHECK(guard.zero_steps[0] == sentinel);   // rejected blob did not mutate

    bad = blob; bad.magic = 0xDEADBEEF;
    CHECK(!robot::calUnpack(bad, guard));   // wrong magic rejected

    bad = blob; bad.version = 99;
    CHECK(!robot::calUnpack(bad, guard));   // wrong version rejected

    // A different joint list (8 -> 10 DOF once, 10 -> 17 servos now) is
    // exactly why the count is stored.
    bad = blob; bad.joints = 10;
    bad.crc = robot::calCrc32(&bad, sizeof bad - sizeof bad.crc);
    CHECK(!robot::calUnpack(bad, guard));   // joint-count mismatch rejected

    bad = blob; bad.zero_steps[2] = 9999;
    bad.crc = robot::calCrc32(&bad, sizeof bad - sizeof bad.crc);
    CHECK(!robot::calUnpack(bad, guard));   // out-of-range zero rejected

    bad = blob; bad.dir[1] = 7;
    bad.crc = robot::calCrc32(&bad, sizeof bad - sizeof bad.crc);
    CHECK(!robot::calUnpack(bad, guard));   // invalid dir rejected

    bad = blob; bad.fitted[12] = 2;
    bad.crc = robot::calCrc32(&bad, sizeof bad - sizeof bad.crc);
    CHECK(!robot::calUnpack(bad, guard));   // invalid fitted flag rejected

    // The blob only means anything under the servo map it was measured with
    // (the 2026-08-02 leg-swap errata: cal measured, THEN the map changed).
    // A blob carrying a different map must be rejected, not silently applied
    // to the wrong servos.
    bad = blob;
    const uint8_t tmp_id = bad.servo_id[0];
    bad.servo_id[0] = bad.servo_id[5];
    bad.servo_id[5] = tmp_id;
    bad.crc = robot::calCrc32(&bad, sizeof bad - sizeof bad.crc);
    CHECK(!robot::calUnpack(bad, guard));   // stale servo map rejected
    CHECK(guard.zero_steps[0] == sentinel);
    // ... and calPack records the CURRENT bus map, so a fresh cal round-trips.
    for (int b = 0; b < obs::kNumBusJoints; ++b) {
        CHECK_EQ(blob.servo_id[b], obs::kBusServoId[b]);
    }

    // v3 -> v4 (the automatic boot migration, #368): the same layout, the
    // legs and the neck byte-exact, the arms' rows kept for `cal show` but
    // NOT FITTED -- they were in the arms' home frame, and `home` now drives
    // a plant-frame angle (home_pose.h), so a v3 arm row is never driven.
    {
        obs::Calibration c3;
        for (int b = 0; b < obs::kNumBusJoints; ++b) {
            c3.zero_steps[b] = 1900 + b * 11;
            c3.dir[b] = (b % 2) ? -1 : 1;
            c3.fitted[b] = 1;                  // the robot: all 17 fitted
        }
        robot::CalBlob v3blob{};
        robot::calPack(c3, v3blob);
        v3blob.version = 3;                    // as a v3 build wrote it
        v3blob.crc = robot::calCrc32(&v3blob, sizeof v3blob - sizeof v3blob.crc);
        obs::Calibration g3 = guard;
        CHECK(!robot::calUnpack(v3blob, g3));  // a v4 build never loads v3 as is
        CHECK(g3.zero_steps[0] == sentinel);
        obs::Calibration m;
        CHECK(robot::calUnpackV3(v3blob, m));
        int arms = 0;
        for (int b = 0; b < obs::kNumBusJoints; ++b) {
            CHECK_EQ(m.zero_steps[b], c3.zero_steps[b]);   // every value kept
            CHECK_EQ(m.dir[b], c3.dir[b]);
            if (robot::isArmBusJoint(b)) {
                ++arms;
                CHECK_EQ(m.fitted[b], 0);                   // arms unfitted
            } else {
                CHECK_EQ(m.fitted[b], c3.fitted[b]);        // legs, neck exact
            }
        }
        CHECK_EQ(arms, 4);
        CHECK(robot::isArmBusJoint(obs::busIndexOfId(14)));
        CHECK(robot::isArmBusJoint(obs::busIndexOfId(17)));
        CHECK(!robot::isArmBusJoint(obs::busIndexOfId(13)));   // the neck
        CHECK(!robot::isArmBusJoint(-1));
        // Re-saved as v4, the legs and the neck are byte-exact with the v3
        // blob (zero, dir, fitted, servo id); only the arms' fitted bytes,
        // the version and the CRC differ.
        robot::CalBlob v4blob{};
        robot::calPack(m, v4blob);
        CHECK_EQ(v4blob.version, 4);
        for (int b = 0; b < obs::kNumBusJoints; ++b) {
            CHECK_EQ(v4blob.zero_steps[b], v3blob.zero_steps[b]);
            CHECK_EQ(v4blob.dir[b], v3blob.dir[b]);
            CHECK_EQ(v4blob.servo_id[b], v3blob.servo_id[b]);
            CHECK_EQ(v4blob.fitted[b],
                     robot::isArmBusJoint(b) ? 0 : v3blob.fitted[b]);
        }
        obs::Calibration m4;
        CHECK(robot::calUnpack(v4blob, m4));
        for (int b = 0; b < obs::kNumBusJoints; ++b) {
            CHECK_EQ(m4.zero_steps[b], m.zero_steps[b]);
            CHECK_EQ(m4.fitted[b], m.fitted[b]);
        }
        // `cal set` on an arm then fits it, and v4 keeps it fitted.
        const int r_el = obs::busIndexOfName("R_elbow");
        m4.zero_steps[r_el] = 3186;
        m4.dir[r_el] = 1;
        m4.fitted[r_el] = 1;
        robot::calPack(m4, v4blob);
        obs::Calibration m5;
        CHECK(robot::calUnpack(v4blob, m5));
        CHECK_EQ(m5.fitted[r_el], 1);
        CHECK_EQ(m5.zero_steps[r_el], 3186);
        // A v3 blob is held to every v4 check but its version.
        robot::CalBlob v3bad = v3blob;
        v3bad.crc ^= 1u;
        CHECK(!robot::calUnpackV3(v3bad, g3));           // corrupt
        v3bad = v3blob;
        v3bad.servo_id[0] = v3bad.servo_id[1];
        v3bad.crc = robot::calCrc32(&v3bad, sizeof v3bad - sizeof v3bad.crc);
        CHECK(!robot::calUnpackV3(v3bad, g3));           // another map
        CHECK(!robot::calUnpackV3(v4blob, g3));          // a v4 is not a v3
        CHECK(g3.zero_steps[0] == sentinel);
    }
    // The defaults (`cal reset`, an uncalibrated boot): 2048 / +1 is no
    // plant-frame arm row, so the arms are NOT FITTED; legs and neck fitted.
    {
        obs::Calibration d;
        robot::calUnfitArms(d);
        for (int b = 0; b < obs::kNumBusJoints; ++b) {
            CHECK_EQ(d.zero_steps[b], 2048);
            CHECK_EQ(d.dir[b], 1);
            CHECK_EQ(d.fitted[b], robot::isArmBusJoint(b) ? 0 : 1);
        }
    }

    // v2 -> v3 (the automatic boot migration): a prototype v2 blob, joint-
    // indexed in the legacy map, lands each value on its JOINT's bus index
    // (by name: the IDs changed with the v6 assembly); those ten are fitted
    // and the ankle rolls, neck and arms are not.
    robot::CalBlobV2 v2{};
    v2.magic = robot::kCalMagic;
    v2.version = 2;
    v2.joints = robot::kLegacyJoints;
    for (int i = 0; i < robot::kLegacyJoints; ++i) {
        v2.zero_steps[i] = robot::kAsBuiltZeroSteps[i];
        v2.dir[i] = robot::kAsBuiltDir[i];
        v2.servo_id[i] = robot::kLegacyServoId[i];
    }
    v2.crc = robot::calCrc32(&v2, sizeof v2 - sizeof v2.crc);
    obs::Calibration m2;
    CHECK(robot::calUnpackV2(v2, m2));
    for (int i = 0; i < robot::kLegacyJoints; ++i) {
        const int b = obs::busIndexOfName(robot::kLegacyJointNames[i]);
        if (b < 0) {
            CHECK(false);
            continue;
        }
        CHECK_EQ(m2.zero_steps[b], v2.zero_steps[i]);
        CHECK_EQ(m2.dir[b], v2.dir[i]);
        CHECK_EQ(m2.fitted[b], 1);
    }
    for (int id = 11; id <= 17; ++id) {
        CHECK_EQ(m2.fitted[obs::busIndexOfId(id)], 0);
    }
    // It is the as-built measurement, and after a v3 round trip it still is.
    CHECK(robot::calIsAsBuilt(m2));
    robot::CalBlob v3{};
    robot::calPack(m2, v3);
    obs::Calibration m3;
    CHECK(robot::calUnpack(v3, m3));
    CHECK(robot::calIsAsBuilt(m3));
    // The policy's view through the migrated cal equals the v2 blob's: the
    // prototype's joints read exactly as before the change.
    for (int j = 0; j < obs::kNumJoints; ++j) {
        const int b = obs::policyToBus(j);
        CHECK_NEAR(obs::stepsToAngle(j, 2048, m3),
                   static_cast<float>(2048 - m3.zero_steps[b]) *
                       (6.283185307f / 4096.0f) *
                       static_cast<float>(m3.dir[b]),
                   1e-6);
    }
    // A v2 blob under another map proves nothing and is refused.
    robot::CalBlobV2 v2bad = v2;
    v2bad.servo_id[0] = 9;
    v2bad.servo_id[5] = 10;
    v2bad.crc = robot::calCrc32(&v2bad, sizeof v2bad - sizeof v2bad.crc);
    CHECK(!robot::calUnpackV2(v2bad, guard));
    v2bad = v2; v2bad.crc ^= 1u;
    CHECK(!robot::calUnpackV2(v2bad, guard));    // corrupt v2 rejected
    CHECK(guard.zero_steps[0] == sentinel);

    // The explicit v1 migration path (`cal migrate`): a well-formed v1 blob
    // unpacks THERE (and only there -- boot's calUnpack requires v3).
    robot::CalBlobV1 v1{};
    v1.magic = robot::kCalMagic;
    v1.version = 1;
    v1.joints = robot::kLegacyJoints;
    for (int i = 0; i < robot::kLegacyJoints; ++i) {
        v1.zero_steps[i] = 1500 + i;
        v1.dir[i] = (i % 2) ? -1 : 1;
    }
    v1.crc = robot::calCrc32(&v1, sizeof v1 - sizeof v1.crc);
    obs::Calibration mig;
    CHECK(robot::calUnpackV1(v1, mig));
    for (int i = 0; i < robot::kLegacyJoints; ++i) {
        const int b = obs::busIndexOfName(robot::kLegacyJointNames[i]);
        if (b < 0) {
            CHECK(false);
            continue;
        }
        CHECK(mig.zero_steps[b] == v1.zero_steps[i]);
        CHECK(mig.dir[b] == v1.dir[i]);
        CHECK(mig.fitted[b] == 1);
    }
    CHECK(!robot::calIsAsBuilt(mig));            // not the as-built values
    robot::CalBlobV1 v1bad = v1;
    v1bad.crc ^= 1u;
    CHECK(!robot::calUnpackV1(v1bad, guard));    // corrupt v1 rejected
    v1bad = v1; v1bad.version = 2;
    v1bad.crc = robot::calCrc32(&v1bad, sizeof v1bad - sizeof v1bad.crc);
    CHECK(!robot::calUnpackV1(v1bad, guard));    // v2 does not sneak in here

    // The auto-migration gate: any single-value drift from the as-built table
    // (a different measurement), or an unfitted prototype servo, is refused.
    obs::Calibration asb = m2;
    const int l_ankle = obs::busIndexOfId(8);
    asb.zero_steps[l_ankle] += 1;                // one tick off on L_ankle
    CHECK(!robot::calIsAsBuilt(asb));
    asb = m2;
    asb.dir[obs::busIndexOfId(7)] =
        static_cast<int8_t>(-asb.dir[obs::busIndexOfId(7)]);
    CHECK(!robot::calIsAsBuilt(asb));
    asb = m2;
    asb.fitted[obs::busIndexOfId(3)] = 0;
    CHECK(!robot::calIsAsBuilt(asb));

    CHECK(robot::calCrc32("123456789", 9) == 0xCBF43926u);   // CRC-32 matches the standard check value
}

void testStepsClamp() {
    // A wrong zero_steps must not produce a target off the encoder range --
    // that is a horn parked on a hard stop drawing stall current.
    obs::Calibration cal;
    for (int b = 0; b < obs::kNumBusJoints; ++b) cal.zero_steps[b] = 4090;
    float angles[obs::kNumJoints];
    float act[obs::kNumJoints];
    for (int i = 0; i < obs::kNumJoints; ++i) act[i] = 1.0f;
    obs::actionToAngles(act, angles);
    for (int i = 0; i < obs::kNumJoints; ++i) {
        const int32_t st = obs::angleToSteps(i, angles[i], cal);
        CHECK(st >= 0 && st <= 4095);   // clamped high-side zero stays in range
    }
    for (int b = 0; b < obs::kNumBusJoints; ++b) cal.zero_steps[b] = 5;
    for (int i = 0; i < obs::kNumJoints; ++i) act[i] = -1.0f;
    obs::actionToAngles(act, angles);
    for (int i = 0; i < obs::kNumJoints; ++i) {
        const int32_t st = obs::angleToSteps(i, angles[i], cal);
        CHECK(st >= 0 && st <= 4095);   // clamped low-side zero stays in range
    }
}

void testCommandShaper() {
    const float dt = obs::kControlDt;
    const float k = 1.0f - expf(-2.0f * 3.14159265358979f *
                                obs::kShaperPoleHz * dt);
    obs::CommandShaper sh;
    CHECK_NEAR(sh.poleHz(), obs::kShaperPoleHz, 0.0);

    // Seeding: after reset(q0), one update toward u lands exactly k^3 of the
    // way there (three cascaded stages, each stepping by k, seeded equal).
    float q0[obs::kNumJoints], u[obs::kNumJoints], y[obs::kNumJoints];
    for (int i = 0; i < obs::kNumJoints; ++i) {
        q0[i] = 0.1f * static_cast<float>(i) - 0.4f;
        u[i] = q0[i] + 0.5f;
    }
    sh.reset(q0);
    CHECK(sh.primed());
    sh.update(u, y);
    for (int i = 0; i < obs::kNumJoints; ++i) {
        CHECK_NEAR(y[i], q0[i] + k * k * k * 0.5f, 1e-5);
    }

    // Step response: monotone (all poles real -- no overshoot), converges,
    // and never leaves the [seed, target] hull.
    float zero[obs::kNumJoints] = {};
    float one[obs::kNumJoints];
    for (int i = 0; i < obs::kNumJoints; ++i) one[i] = 1.0f;
    sh.reset(zero);
    float prev = 0.0f;
    float resp[200];
    for (int t = 0; t < 200; ++t) {
        sh.update(one, y);
        resp[t] = y[0];
        CHECK(y[0] >= prev - 1e-7f);       // monotone
        CHECK(y[0] <= 1.0f + 1e-6f);       // no overshoot
        prev = y[0];
    }
    CHECK_NEAR(resp[199], 1.0f, 1e-4);     // converged (DC gain exactly 1)

    // Smoothness -- the reason this class exists. The discrete second
    // difference (acceleration) of the step response must be a small fraction
    // of the step; the RAW staircase concentrates the whole unit step in one
    // sample (|d2| == 1). This is "second derivative continuous" in the
    // sampled domain: bounded and slowly-varying, not impulsive.
    float d2max = 0.0f;
    for (int t = 2; t < 200; ++t) {
        const float d2 = fabsf((resp[t] - resp[t - 1]) -
                               (resp[t - 1] - resp[t - 2]));
        if (d2 > d2max) d2max = d2;
    }
    CHECK(d2max < 0.15f);                  // vs 1.0 for the raw staircase

    // In-place update is safe (ctrl_task shapes `angle` into itself).
    sh.reset(zero);
    float inout[obs::kNumJoints];
    for (int i = 0; i < obs::kNumJoints; ++i) inout[i] = 1.0f;
    sh.update(inout, inout);
    CHECK_NEAR(inout[0], k * k * k, 1e-5);

    // invalidate(): the next update self-seeds from its target (defensive
    // path; ctrl_task/sil reseed from measured q first).
    sh.invalidate();
    CHECK(!sh.primed());
    sh.update(u, y);
    for (int i = 0; i < obs::kNumJoints; ++i) CHECK_NEAR(y[i], u[i], 0.0);

    // A pole change mid-run is continuous: state carries over, only the
    // per-stage gain changes.
    sh.setPole(3.0f, dt);
    CHECK_NEAR(sh.poleHz(), 3.0f, 0.0);
    sh.update(u, y);
    for (int i = 0; i < obs::kNumJoints; ++i) CHECK_NEAR(y[i], u[i], 1e-6);
}

void testGoalSpeed() {
    const float dt = obs::kControlDt;
    // Zero error: the floor, never 0 (0 == UNLIMITED on the wire, which is
    // exactly the slam this path exists to remove).
    CHECK_EQ(obs::goalSpeedSteps(2048, 2048), obs::kGoalSpeedFloor);
    // Mid-range: |err| / dt with headroom, symmetric in sign.
    const int32_t want20 = static_cast<int32_t>(
        lrintf(20.0f / dt * obs::kGoalSpeedHeadroom));
    CHECK_EQ(obs::goalSpeedSteps(2068, 2048), want20);
    CHECK_EQ(obs::goalSpeedSteps(2028, 2048), want20);
    // Large error (a disturbance, or a joint that never answered): clamps to
    // the servo's max -- the legacy stiffness is the ceiling, not lost.
    CHECK_EQ(obs::goalSpeedSteps(4095, 0), obs::kGoalSpeedMax);
    CHECK_EQ(obs::goalSpeedSteps(0, 4095), obs::kGoalSpeedMax);
}

void testLimitBrakeSpeed() {
    const float dt = obs::kControlDt;
    const float a = 2000.0f * obs::kDegToRad;
    const float u = a * dt * dt;              // the one-tick braking distance
    CHECK_NEAR(obs::limitBrakeSpeed(0.0f, a, dt), 0.0f, 0.0);
    CHECK_NEAR(obs::limitBrakeSpeed(-1.0f, a, dt), 0.0f, 0.0);
    CHECK_NEAR(obs::limitBrakeSpeed(1.0f, 0.0f, dt), 0.0f, 0.0);
    // Within one tick's braking distance: land in one tick (dist / dt).
    CHECK_NEAR(obs::limitBrakeSpeed(0.5f * u, a, dt), 0.5f * u / dt, 1e-6);
    CHECK_NEAR(obs::limitBrakeSpeed(u, a, dt), a * dt, 1e-5);
    // On the triangular numbers m = k(k+1)/2 the speed is exactly k a dt
    // (k braking ticks of a dt each), and between them it is linear.
    for (int k = 1; k < 40; ++k) {
        const float m = 0.5f * static_cast<float>(k * (k + 1));
        CHECK_NEAR(obs::limitBrakeSpeed(m * u, a, dt),
                   static_cast<float>(k) * a * dt, 2e-5 * k);
    }
    // Monotone, continuous, and below the continuous-time sqrt(2 a d) by
    // less than one tick of deceleration.
    float prev = 0.0f;
    for (int i = 1; i <= 4000; ++i) {
        const float d = 1e-4f * static_cast<float>(i);
        const float vb = obs::limitBrakeSpeed(d, a, dt);
        CHECK(vb >= prev - 1e-6f);
        CHECK(vb - prev <= 1e-4f / dt * 1.01f);   // no jump: slope <= 1/dt
        CHECK(vb <= sqrtf(2.0f * a * d) + 1e-5f);
        CHECK(vb >= sqrtf(2.0f * a * d) - a * dt);
        prev = vb;
    }
    // The S-curve boxcar: off without a jerk limit, ceil(2a / (j dt)), capped.
    CHECK_EQ(obs::limitTaps(a, 0.0f, dt), 1);
    CHECK_EQ(obs::limitTaps(a, 20000.0f * obs::kDegToRad, dt), 10);   // exact ratio
    CHECK_EQ(obs::limitTaps(a, 30000.0f * obs::kDegToRad, dt), 7);
    CHECK_EQ(obs::limitTaps(a, 1.0e7f * obs::kDegToRad, dt), 1);
    CHECK_EQ(obs::limitTaps(a, 100.0f * obs::kDegToRad, dt), obs::kLimitMaxTaps);
}

// Drive one joint set of a limiter to a static target from rest; check the
// bounds every tick. Returns the ticks to arrival.
int limitStepCheck(float vmax, float amax, float jmax, float x0, float x1) {
    const float dt = obs::kControlDt;
    obs::MotionLimiter lim;
    lim.configure(vmax, amax, jmax, dt);
    float q[obs::kNumJoints], tgt[obs::kNumJoints], p[obs::kNumJoints],
        v[obs::kNumJoints];
    for (int i = 0; i < obs::kNumJoints; ++i) {
        q[i] = x0;
        tgt[i] = x1;
    }
    lim.reset(q);
    const float s = x1 > x0 ? 1.0f : -1.0f;
    float pv = 0.0f, pa = 0.0f, pp = x0;
    int arrived = -1;
    const int taps = lim.taps();
    for (int t = 0; t < 600; ++t) {
        lim.update(tgt, p, v);
        const float acc = (v[0] - pv) / dt;
        CHECK(fabsf(v[0]) <= vmax * (1.0f + 1e-5f));            // vmax
        CHECK(fabsf(acc) <= amax * (1.0f + 1e-4f) + 1e-3f);     // amax
        CHECK(s * (p[0] - x1) <= 1e-6f);                        // never past it
        CHECK(s * v[0] >= -1e-5f);             // never backs up (float noise only)
        if (taps > 1 && t > 0) {
            // jerk bound of the boxcar: |da| <= 2 amax / taps per tick
            CHECK(fabsf(acc - pa) <= 2.0f * amax / static_cast<float>(taps) *
                                          (1.0f + 1e-3f) + 1e-2f);
        }
        // the output's velocity is its displacement: what the goal speed
        // tells the servo to slew at is where the next goal is
        CHECK(fabsf((p[0] - pp) - v[0] * dt) < 2e-6f);
        pp = p[0];
        for (int i = 1; i < obs::kNumJoints; ++i) CHECK_NEAR(p[i], p[0], 0.0);
        // there, at rest (to float32 resolution: an ulp of p over dt)
        if (arrived < 0 && fabsf(p[0] - x1) <= 1e-6f && fabsf(v[0]) <= 1e-4f) {
            arrived = t + 1;
        }
        pv = v[0];
        pa = acc;
    }
    CHECK(arrived > 0);
    CHECK(fabsf(p[0] - x1) <= 1e-6f && fabsf(v[0]) <= 1e-5f);   // and stays
    return arrived;
}

void testMotionLimiter() {
    const float dt = obs::kControlDt;
    const float D = obs::kDegToRad;
    obs::MotionLimiter off;
    CHECK(!off.enabled());
    off.configure(200.0f * D, 0.0f, 0.0f, dt);
    CHECK(!off.enabled());

    // A 60 deg move at 200 deg/s, 2000 deg/s^2: the trapezoid's 0.4 s
    // (60/200 + 200/2000), on the tick grid -- the braking curve is the
    // time-optimal discrete stop, so no slack is lost to the look-ahead.
    CHECK_EQ(limitStepCheck(200.0f * D, 2000.0f * D, 0.0f, 0.0f, 60.0f * D), 20);
    CHECK_EQ(limitStepCheck(200.0f * D, 1000.0f * D, 0.0f, 0.0f, 60.0f * D), 25);
    // short moves never reach vmax (triangle), both signs, other limits
    limitStepCheck(200.0f * D, 2000.0f * D, 0.0f, 0.3f, 0.25f);
    limitStepCheck(150.0f * D, 4000.0f * D, 0.0f, -0.5f, 1.2f);
    limitStepCheck(50.0f * D, 300.0f * D, 0.0f, 1.0f, -1.0f);
    // S-curve: the same bounds, jerk-limited, a (taps - 1) / 2 tick delay
    const int n_s = limitStepCheck(200.0f * D, 2000.0f * D, 20000.0f * D, 0.0f,
                                   60.0f * D);
    CHECK_EQ(n_s, 20 + 10 - 1);
    limitStepCheck(100.0f * D, 3000.0f * D, 50000.0f * D, 0.4f, -0.6f);

    // Braking look-ahead under a moving target that stops: a target running
    // ahead at 300 deg/s (faster than vmax) and then holding still is reached
    // at rest, never passed.
    {
        obs::MotionLimiter lim;
        lim.configure(200.0f * D, 2000.0f * D, 0.0f, dt);
        float z[obs::kNumJoints] = {}, x[obs::kNumJoints], p[obs::kNumJoints],
            v[obs::kNumJoints];
        lim.reset(z);
        float xt = 0.0f, pv = 0.0f;
        for (int t = 0; t < 200; ++t) {
            if (t < 10) xt += 300.0f * D * dt;
            for (int i = 0; i < obs::kNumJoints; ++i) x[i] = xt;
            lim.update(x, p, v);
            CHECK(p[0] <= xt + 1e-6f);
            CHECK(fabsf(v[0] - pv) <= 2000.0f * D * dt * (1.0f + 1e-5f));
            pv = v[0];
        }
        CHECK_NEAR(p[0], xt, 0.0);
        CHECK_NEAR(v[0], 0.0f, 0.0);
    }

    // A target that REVERSES: still never more than amax, and it brakes,
    // turns and settles on the new target.
    {
        obs::MotionLimiter lim;
        lim.configure(200.0f * D, 2000.0f * D, 0.0f, dt);
        float z[obs::kNumJoints] = {}, x[obs::kNumJoints], p[obs::kNumJoints],
            v[obs::kNumJoints];
        lim.reset(z);
        float pv = 0.0f;
        for (int t = 0; t < 120; ++t) {
            for (int i = 0; i < obs::kNumJoints; ++i) x[i] = t < 8 ? 1.0f : -0.2f;
            lim.update(x, p, v);
            CHECK(fabsf(v[0] - pv) <= 2000.0f * D * dt * (1.0f + 1e-5f));
            pv = v[0];
        }
        CHECK_NEAR(p[0], -0.2f, 1e-6);
        CHECK_NEAR(v[0], 0.0f, 1e-6);
    }

    // Seeding, in-place update, invalidate, and a live limit change.
    {
        obs::MotionLimiter lim;
        lim.configure(200.0f * D, 2000.0f * D, 0.0f, dt);
        float q0[obs::kNumJoints], io[obs::kNumJoints], v[obs::kNumJoints];
        for (int i = 0; i < obs::kNumJoints; ++i) q0[i] = 0.1f * static_cast<float>(i);
        lim.reset(q0);
        CHECK(lim.primed());
        for (int i = 0; i < obs::kNumJoints; ++i) io[i] = q0[i] + 1.0f;
        lim.update(io, io, v);           // first tick from rest: one tick of amax
        for (int i = 0; i < obs::kNumJoints; ++i) {
            CHECK_NEAR(v[i], 2000.0f * D * dt, 1e-6);
            CHECK_NEAR(io[i], q0[i] + 2000.0f * D * dt * dt, 1e-6);
        }
        // a live change keeps the state: the velocity carries over
        lim.configure(100.0f * D, 500.0f * D, 0.0f, dt);
        for (int i = 0; i < obs::kNumJoints; ++i) io[i] = q0[i] + 1.0f;
        float v2[obs::kNumJoints];
        lim.update(io, io, v2);
        CHECK_NEAR(v2[0], v[0] + 500.0f * D * dt, 1e-6);
        lim.invalidate();
        CHECK(!lim.primed());
        for (int i = 0; i < obs::kNumJoints; ++i) io[i] = q0[i];
        lim.update(io, io, v);           // self-seeds at its target, at rest
        CHECK_NEAR(io[3], q0[3], 0.0);
        CHECK_NEAR(v[3], 0.0f, 0.0);
    }
}

void testLimitGoalSpeed() {
    // At rest: the floor, never 0 (0 == UNLIMITED on the wire).
    CHECK_EQ(obs::limitGoalSpeedSteps(0.0f), obs::kGoalSpeedFloor);
    CHECK_EQ(obs::limitGoalSpeedSteps(NAN), obs::kGoalSpeedFloor);
    // 200 deg/s = 2275.6 steps/s, x1.25, either sign.
    const float v = 200.0f * obs::kDegToRad;
    const int32_t want = static_cast<int32_t>(lrintf(200.0f / 360.0f * 4096.0f * 1.25f));
    CHECK(abs(static_cast<int>(obs::limitGoalSpeedSteps(v)) - want) <= 1);
    CHECK_EQ(obs::limitGoalSpeedSteps(v), obs::limitGoalSpeedSteps(-v));
    CHECK_EQ(obs::limitGoalSpeedSteps(100.0f), obs::kGoalSpeedMax);
}

int main() {
    testSpecMatchesVectors();
    testServoIdMapIsAPermutation();
    testFramesMatchTheSim();
    testHistoryOrdering();
    testGaitClockWraps();
    testGaitClockCoast();
    testTickGaitClock();
    testActionToAngles();
    testAngleToSteps();
    testBusAngleToStepsRaw();
    testBusMap();
    testHomePose();
    testCalGuard();
    testVelocityEstimator();
    testCommandShaper();
    testGoalSpeed();
    testLimitBrakeSpeed();
    testMotionLimiter();
    testLimitGoalSpeed();
    testImuMaths();
    testCalBlob();
    testImuCalBlob();
    testStepsClamp();
    return testutil::report("obs");
}
