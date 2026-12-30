// flailguard::Detector -- the armed loop's "the policy is doing something
// clearly wrong" guard (ctrl_task.cpp).
//
// Asserted:
//   * each criterion (pose / rate / tilt / chatter) trips on what it should
//     and not on what it should not: a short excursion, a joint inside its
//     limit, a walk command (pose only), the takeover ramp (pose only), a
//     smooth gait-like target, an attitude gap
//   * one event per run; reset() is a fresh run
//   * THE RECORDING: the 2026-11-01 policy-stand failure (vectors/
//     flail_vectors.h, tools/gen_flail_vectors.py) -- no criterion trips in
//     the clean first 3 s, and the guard trips by 3.5 s. Each criterion's own
//     trip time is printed (docs/first-policy-stand.md quotes them).
#include "flailguard/flailguard.h"
#include "flailguard/heading_hold.h"

#include <math.h>
#include <stdio.h>

#include "test_util.h"
#include "vectors/flail_vectors.h"

using flailguard::Detector;
using flailguard::Input;
using flailguard::Limits;
using flailguard::Trip;

namespace {

constexpr uint32_t kDt = 20;   // ms, the 50 Hz loop
constexpr int kN = 12;
constexpr float kDeg = 1.0f / 57.29578f;

struct Rig {
    float target[kN] = {};
    float raw[kN] = {};
    float stand[kN] = {};
    float limit[kN];
    float up[3] = {0.0f, 0.0f, 1.0f};
    float gyro[3] = {0.0f, 0.0f, 0.0f};
    bool stand_cmd = true;
    bool pose_armed = true;
    bool imu_valid = true;
    bool walking = false;
    Rig() {
        for (float& l : limit) l = 15.0f * kDeg;
    }
    Input in() const {
        Input i;
        i.n = kN;
        i.target = target;
        i.raw = raw;
        i.stand = stand;
        i.pose_limit = limit;
        i.stand_cmd = stand_cmd;
        i.pose_armed = pose_armed;
        i.imu_valid = imu_valid;
        i.walking = walking;
        i.up = up;
        i.gyro = gyro;
        return i;
    }
    void tilt(float deg) {
        up[0] = 0.0f;
        up[1] = -sinf(deg * kDeg);
        up[2] = cosf(deg * kDeg);
    }
};

// Run `ms` of the rig unchanged; returns the first trip and the ms into the
// run it came at (or kNone).
Trip run(Detector& d, const Rig& r, uint32_t ms, uint32_t* at = nullptr) {
    for (uint32_t t = 0; t < ms; t += kDt) {
        const Trip e = d.update(r.in(), kDt);
        if (e != Trip::kNone) {
            if (at) *at = t;
            return e;
        }
    }
    return Trip::kNone;
}

void testTable() {
    const Limits& L = flailguard::kLimits;
    CHECK_EQ(L.pose_hold_ms, 300u);
    CHECK_NEAR(L.rate_rad_s, 1.5, 1e-6);
    CHECK_NEAR(L.rate_tau_s, 0.2, 1e-6);
    CHECK_NEAR(L.tilt_deg, 20.0, 1e-6);
    CHECK_EQ(L.tilt_hold_ms, 200u);
    CHECK_NEAR(L.chatter_rad_s, 7.0, 1e-6);
    CHECK_NEAR(L.chatter_tau_s, 0.1, 1e-6);
    CHECK_EQ(L.criteria, flailguard::kCritAll);
    // Earlier than the fall guard, which stays 45 deg (fallguard.h).
    CHECK(L.tilt_deg < 45.0f);
    // Every joint of both policy specs has a row; unknown names a default.
    const char* names[] = {"L_hip_yaw", "R_hip_roll", "L_hip_pitch", "R_knee",
                           "L_ankle", "R_ankle_roll", "neck", nullptr};
    for (const char* n : names) {
        const float l = flailguard::poseLimitDeg(n);
        CHECK(l >= 10.0f && l <= 30.0f);
    }
    CHECK_NEAR(flailguard::poseLimitDeg("R_knee"), 15.0, 1e-6);
    CHECK(!strcmp(flailguard::tripName(Trip::kChatter), "chatter"));
}

void testQuietStand() {
    // Small steady offsets, a still torso: ten seconds, nothing.
    Detector d;
    Rig r;
    for (int j = 0; j < kN; ++j) {
        r.target[j] = r.raw[j] = static_cast<float>(j % 3 - 1) * 4.0f * kDeg;
    }
    r.tilt(3.0f);
    r.gyro[0] = 0.05f;
    CHECK(run(d, r, 10000) == Trip::kNone);
    CHECK(!d.tripped());
    CHECK(d.peakTiltDeg() > 2.9f && d.peakTiltDeg() < 3.1f);
    CHECK(d.peakPoseDeg() > 3.9f && d.peakPoseDeg() < 4.1f);
}

void testPose() {
    {
        // One joint 16 deg out, held: trips exactly 300 ms after it started.
        Detector d;
        Rig r;
        r.target[3] = -16.0f * kDeg;
        uint32_t at = 0;
        CHECK(run(d, r, 2000, &at) == Trip::kPose);
        CHECK_EQ(at, 300u);
        CHECK_EQ(d.tripJoint(), 3);
        CHECK_NEAR(d.tripValue(), 16.0, 1e-3);
        CHECK_EQ(d.ticks(), at / kDt + 1);   // counted up to the tripping tick
        // ... and only once.
        CHECK(run(d, r, 2000) == Trip::kNone);
        CHECK(d.trip() == Trip::kPose);
        CHECK_EQ(d.ticks(), at / kDt + 1);   // a tripped guard stops counting
        d.reset();
        CHECK(!d.tripped());
        CHECK_EQ(d.ticks(), 0u);
    }
    {
        // 14 deg: inside the limit, forever.
        Detector d;
        Rig r;
        r.target[7] = 14.0f * kDeg;
        CHECK(run(d, r, 5000) == Trip::kNone);
    }
    {
        // 280 ms out, back for one tick, 280 ms out: the run restarts.
        Detector d;
        Rig r;
        for (int k = 0; k < 5; ++k) {
            r.target[1] = 20.0f * kDeg;
            CHECK(run(d, r, 280) == Trip::kNone);
            r.target[1] = 0.0f;
            CHECK(run(d, r, 20) == Trip::kNone);
        }
    }
    {
        // A walk command: the joints are meant to leave the stand pose.
        Detector d;
        Rig r;
        r.stand_cmd = false;
        r.target[2] = 40.0f * kDeg;
        CHECK(run(d, r, 3000) == Trip::kNone);
        // The same pose at the stand command trips.
        r.stand_cmd = true;
        CHECK(run(d, r, 3000) == Trip::kPose);
    }
    {
        // The takeover ramp blends from wherever the robot was armed: pose is
        // not judged until it is done.
        Detector d;
        Rig r;
        r.pose_armed = false;
        r.target[9] = -30.0f * kDeg;
        CHECK(run(d, r, 1000) == Trip::kNone);
        r.pose_armed = true;
        uint32_t at = 0;
        CHECK(run(d, r, 1000, &at) == Trip::kPose);
        CHECK_EQ(at, 300u);
    }
    {
        // Per-joint limits: a joint given 25 deg tolerates 20.
        Detector d;
        Rig r;
        r.limit[4] = 25.0f * kDeg;
        r.target[4] = 20.0f * kDeg;
        CHECK(run(d, r, 2000) == Trip::kNone);
    }
}

void testRate() {
    {
        // 2 rad/s held: the 0.2 s EMA crosses 1.5 at -0.2 ln(0.25) = 0.277 s.
        Detector d;
        Rig r;
        r.gyro[1] = 2.0f;
        uint32_t at = 0;
        CHECK(run(d, r, 2000, &at) == Trip::kRate);
        CHECK(at >= 240u && at <= 300u);
        CHECK(d.tripValue() > 1.5f);
    }
    {
        // A 60 ms 3 rad/s jolt (a footfall, a bump) does not.
        Detector d;
        Rig r;
        r.gyro[0] = 3.0f;
        CHECK(run(d, r, 60) == Trip::kNone);
        r.gyro[0] = 0.0f;
        CHECK(run(d, r, 2000) == Trip::kNone);
        CHECK(d.peakRate() < 1.5f);
    }
    {
        // 1.4 rad/s forever: under the line.
        Detector d;
        Rig r;
        r.gyro[2] = 1.4f;
        CHECK(run(d, r, 5000) == Trip::kNone);
    }
    {
        // An invalid attitude is no decision: a fast gyro on invalid samples
        // never trips anything.
        Detector d;
        Rig r;
        r.imu_valid = false;
        r.gyro[0] = 9.0f;
        r.tilt(60.0f);
        CHECK(run(d, r, 3000) == Trip::kNone);
        CHECK_NEAR(d.rateEma(), 0.0, 1e-9);
    }
}

void testTilt() {
    {
        Detector d;
        Rig r;
        r.tilt(25.0f);
        uint32_t at = 0;
        CHECK(run(d, r, 2000, &at) == Trip::kTilt);
        CHECK_EQ(at, 200u);
        CHECK_NEAR(d.tripValue(), 25.0, 0.01);
    }
    {
        Detector d;
        Rig r;
        r.tilt(19.0f);
        CHECK(run(d, r, 5000) == Trip::kNone);
    }
    {
        // A gap in the attitude breaks the run.
        Detector d;
        Rig r;
        for (int k = 0; k < 5; ++k) {
            r.tilt(30.0f);
            r.imu_valid = true;
            CHECK(run(d, r, 180) == Trip::kNone);
            r.imu_valid = false;
            CHECK(run(d, r, 20) == Trip::kNone);
        }
    }
}

void testChatter() {
    {
        // +/-8.6 deg sign-flipping every tick on every joint: 0.3 rad per tick
        // of target change = 15 rad/s. Trips within a few ticks.
        Detector d;
        Rig r;
        uint32_t at = 0;
        Trip got = Trip::kNone;
        for (int k = 0; k < 100 && got == Trip::kNone; ++k) {
            for (int j = 0; j < kN; ++j) r.raw[j] = (k & 1 ? 0.15f : -0.15f);
            got = d.update(r.in(), kDt);
            at = static_cast<uint32_t>(k) * kDt;
        }
        CHECK(got == Trip::kChatter);
        CHECK(at <= 200u);
    }
    {
        // A smooth gait-like target on every joint (1.5 Hz, +/-0.5 rad, mean
        // |rate| 3 rad/s, peak 4.7): not chatter.
        Detector d;
        Rig r;
        r.stand_cmd = false;    // a walk
        for (int k = 0; k < 500; ++k) {
            const float t = static_cast<float>(k) * 0.02f;
            for (int j = 0; j < kN; ++j) {
                r.raw[j] = r.target[j] = 0.5f * sinf(6.2831853f * 1.5f * t + 0.5f * static_cast<float>(j));
            }
            CHECK(d.update(r.in(), kDt) == Trip::kNone);
        }
        CHECK(d.peakChatter() > 2.0f && d.peakChatter() < 7.0f);
    }
    {
        // A non-finite target restarts the difference instead of poisoning it.
        Detector d;
        Rig r;
        r.raw[0] = NAN;
        CHECK(run(d, r, 200) == Trip::kNone);
        r.raw[0] = 0.0f;
        CHECK(run(d, r, 2000) == Trip::kNone);
        CHECK(isfinite(d.chatterEma()));
    }
}

void testCriteriaMask() {
    Limits L = flailguard::kLimits;
    L.criteria = flailguard::kCritPose;
    Detector d(L);
    Rig r;
    r.tilt(40.0f);
    r.gyro[0] = 5.0f;
    CHECK(run(d, r, 3000) == Trip::kNone);    // only pose judged
    CHECK(d.peakRate() > 4.0f);               // ... the others still measured
}

// -- the recording ------------------------------------------------------------

struct Replay {
    Trip trip = Trip::kNone;
    float t = -1.0f;        // s from the arm
    float value = 0.0f;
    int joint = -1;
    float peak_rate_3s = 0, peak_chatter_3s = 0, peak_pose_3s = 0, peak_tilt_3s = 0;
};

Replay replay(uint8_t criteria) {
    Limits L = flailguard::kLimits;
    L.criteria = criteria;
    Detector d(L);
    float stand[flailvec::kNumJoints] = {};
    float limit[flailvec::kNumJoints];
    for (int j = 0; j < flailvec::kNumJoints; ++j) {
        limit[j] = flailguard::poseLimitDeg(flailvec::kJointNames[j]) * kDeg;
    }
    Replay out;
    unsigned prev_tick = flailvec::kTicks[0].tick - 1;
    for (int k = 0; k < flailvec::kNumTicks; ++k) {
        const flailvec::Tick& tk = flailvec::kTicks[k];
        Input in;
        in.n = flailvec::kNumJoints;
        in.target = tk.target;
        in.raw = tk.raw;
        in.stand = stand;
        in.pose_limit = limit;
        // ctrl_task's stand gate: locomotion and lift at zero, crouch 1.
        in.stand_cmd = fabsf(tk.cmd[0]) <= 0.05f && fabsf(tk.cmd[1]) <= 0.05f &&
                       fabsf(tk.cmd[2]) <= 0.05f && fabsf(tk.cmd[3] - 1.0f) <= 0.05f &&
                       fabsf(tk.cmd[4]) < 0.5f;
        // The takeover ramp: 50 acting ticks (kArmRampMs 1000).
        in.pose_armed = k >= 50;
        in.imu_valid = tk.imu_valid;
        in.up = tk.up;
        in.gyro = tk.gyro;
        const uint32_t dt = 20u * (tk.tick - prev_tick);
        prev_tick = tk.tick;
        const Trip e = d.update(in, dt);
        if (tk.t < 3.0f) {
            out.peak_rate_3s = d.peakRate();
            out.peak_chatter_3s = d.peakChatter();
            out.peak_pose_3s = d.peakPoseDeg();
            out.peak_tilt_3s = d.peakTiltDeg();
        }
        if (e != Trip::kNone) {
            out.trip = e;
            out.t = tk.t;
            out.value = d.tripValue();
            out.joint = d.tripJoint();
            break;
        }
    }
    return out;
}

void testRecording() {
    // The fixture is the one this test was tuned on: armed at tick 11232, all
    // stand commands, 4 s.
    CHECK_EQ(flailvec::kNumJoints, 12);
    CHECK(flailvec::kNumTicks >= 195);
    CHECK(flailvec::kTicks[flailvec::kNumTicks - 1].t > 3.9f);

    struct Case {
        const char* name;
        uint8_t mask;
    };
    const Case cases[] = {
        {"pose", flailguard::kCritPose},       {"rate", flailguard::kCritRate},
        {"tilt", flailguard::kCritTilt},       {"chatter", flailguard::kCritChatter},
        {"ALL (as flashed)", flailguard::kCritAll},
    };
    Replay all;
    for (const Case& c : cases) {
        const Replay r = replay(c.mask);
        if (r.trip == Trip::kNone) {
            printf("  flail replay %-17s no trip in the first %.1f s\n", c.name,
                   static_cast<double>(flailvec::kTicks[flailvec::kNumTicks - 1].t));
        } else {
            printf("  flail replay %-17s trips at %.2f s (%s, %.2f%s%s%s)\n", c.name,
                   static_cast<double>(r.t), flailguard::tripName(r.trip),
                   static_cast<double>(r.value),
                   (r.trip == Trip::kPose || r.trip == Trip::kTilt) ? " deg" : " rad/s",
                   r.joint >= 0 ? ", " : "", r.joint >= 0 ? flailvec::kJointNames[r.joint] : "");
        }
        // Nothing in the clean first 3 s, whatever the criterion.
        CHECK(r.trip == Trip::kNone || r.t >= 3.0f);
        if (c.mask == flailguard::kCritAll) all = r;
    }
    printf("  clean 0-3 s peaks: rate EMA %.2f rad/s (limit %.1f), chatter EMA %.2f rad/s "
           "(limit %.1f), written-target deviation %.1f deg (limit 15, not sustained), "
           "tilt %.1f deg (limit %.0f)\n",
           static_cast<double>(all.peak_rate_3s), static_cast<double>(flailguard::kLimits.rate_rad_s),
           static_cast<double>(all.peak_chatter_3s),
           static_cast<double>(flailguard::kLimits.chatter_rad_s),
           static_cast<double>(all.peak_pose_3s), static_cast<double>(all.peak_tilt_3s),
           static_cast<double>(flailguard::kLimits.tilt_deg));
    // The guard as flashed trips by 3.5 s.
    CHECK(all.trip != Trip::kNone);
    CHECK(all.t >= 3.0f && all.t <= 3.5f);
    // Rate and chatter each catch it on their own by 3.5 s; pose by 3.6.
    const Replay rate = replay(flailguard::kCritRate);
    const Replay chat = replay(flailguard::kCritChatter);
    const Replay pose = replay(flailguard::kCritPose);
    CHECK(rate.trip == Trip::kRate && rate.t <= 3.5f);
    CHECK(chat.trip == Trip::kChatter && chat.t <= 3.5f);
    CHECK(pose.trip == Trip::kPose && pose.t <= 3.6f);
    // Margins in the clean 3 s: each filtered criterion stayed under 80 % of
    // its line, so the thresholds are not tuned to a hair.
    CHECK(all.peak_rate_3s < 0.8f * flailguard::kLimits.rate_rad_s);
    CHECK(all.peak_chatter_3s < 0.8f * flailguard::kLimits.chatter_rad_s);
    CHECK(all.peak_tilt_3s < 0.5f * flailguard::kLimits.tilt_deg);
}

// WalkRecovery (Tom 2026-11-05): a trip during a walk -> the stand, not a hold.
//   * a trip with no moving command this run, or after recent_ms of stand, holds
//   * a trip during a walk command, and one up to recent_ms after it ends (the
//     robot's 11-05 trip came 0.2 s after the one-cycle stride command), recovers
//   * once per run: a second trip holds; reset() is a fresh run
//   * the guard pauses for grace_ms, graceJustEnded() fires exactly once
//   * the command reaches the stand over ramp_ms, monotonically, never overshooting
// The walking rate limit (Tom 2026-11-05, for a 5-step walk): 2.5 rad/s while
// walking, 1.5 at the stand; tilt is the same either way.
void testWalkRate() {
    CHECK_NEAR(flailguard::kLimits.rate_walk_rad_s, 3.0f, 1e-6f);
    {   // 2.0 rad/s walking: under the walking line
        Detector d; Rig r; r.walking = true; r.stand_cmd = false; r.gyro[2] = 2.0f;
        CHECK(run(d, r, 5000) == Trip::kNone);
    }
    {   // the same 2.0 at the stand: trips, as before
        Detector d; Rig r; r.gyro[2] = 2.0f;
        CHECK(run(d, r, 2000) == Trip::kRate);
    }
    {   // 2.8 rad/s walking: under the 3.0 walking line
        Detector d; Rig r; r.walking = true; r.stand_cmd = false; r.gyro[1] = 2.8f;
        CHECK(run(d, r, 5000) == Trip::kNone);
    }
    {   // 3.5 rad/s walking: trips on the walking line
        Detector d; Rig r; r.walking = true; r.stand_cmd = false; r.gyro[1] = 3.5f;
        CHECK(run(d, r, 2000) == Trip::kRate);
        CHECK(d.tripValue() > 3.0f);
    }
    {   // tilt is unchanged while walking: 25 deg for 200 ms still trips
        Detector d; Rig r; r.walking = true; r.stand_cmd = false; r.tilt(25.0f);
        CHECK(run(d, r, 1000) == Trip::kTilt);
    }
    {   // WalkRecovery::walkingRecent: a walk now / within recent_ms, and not once recovered
        flailguard::WalkRecovery w;
        CHECK(!w.walkingRecent());
        w.tick(true, kDt);
        CHECK(w.walkingRecent());
        for (int i = 0; i < 100; ++i) w.tick(false, kDt);     // 2000 ms of stand
        CHECK(w.walkingRecent());
        w.tick(false, kDt);                                     // 2020 ms
        CHECK(!w.walkingRecent());
        w.tick(true, kDt);
        CHECK(w.onTrip());
        CHECK(!w.walkingRecent());                              // recovering: the stand line
    }
}

// The grace window judges tilt alone (kGraceLimits, 2026-11-06): a fallen robot is caught
// at 20 deg / 200 ms while rate, chatter and pose wait out the stop.
void testGraceLimits() {
    CHECK(flailguard::kGraceLimits.criteria == flailguard::kCritTilt);
    {   // a 3 rad/s body during the grace: no trip
        Detector d(flailguard::kGraceLimits); Rig r; r.walking = true; r.stand_cmd = false; r.gyro[2] = 3.0f;
        CHECK(run(d, r, 2000) == Trip::kNone);
    }
    {   // 35 deg held (the 11-06 robot on the floor): trips on tilt within ~200 ms
        Detector d(flailguard::kGraceLimits); Rig r; r.walking = true; r.stand_cmd = false; r.tilt(35.0f);
        uint32_t at = 0;
        CHECK(run(d, r, 1000, &at) == Trip::kTilt);
        CHECK(at <= 260u);
    }
    {   // chatter / pose ignored during the grace
        Detector d(flailguard::kGraceLimits); Rig r; r.stand_cmd = true;
        for (int i = 0; i < kN; ++i) r.target[i] = 30.0f * kDeg;
        CHECK(run(d, r, 2000) == Trip::kNone);
    }
}

// The stop grace (#266): pose waits for the coasting gait clock after a walk command ends,
// for at most pose_grace_ms; every other criterion does not. Off (0) is the guard as it was.
struct Stop {
    Trip trip = Trip::kNone;
    uint32_t at = 0;             // ms after the walk command ended
    bool deferred = false;
};
// 1 s of walk, then the stand: the clock coasts for coast_ms, the L knee's target is `deg` off
// the stand from from_ms to to_ms after the command ended.
Stop stopRun(uint32_t grace_ms, uint32_t coast_ms, uint32_t from_ms, uint32_t to_ms,
             float deg = 50.0f, float gyro = 0.0f, float tilt = 0.0f) {
    Detector d;
    Rig r;
    r.stand_cmd = false;
    r.walking = true;
    const auto in = [&](bool coasting) {
        Input i = r.in();
        i.pose_grace_ms = grace_ms;
        i.clock_coasting = coasting;
        return i;
    };
    for (uint32_t t = 0; t < 1000; t += kDt) CHECK(d.update(in(false), kDt) == Trip::kNone);
    r.stand_cmd = true;
    r.gyro[0] = gyro;
    r.tilt(tilt);
    Stop s;
    for (uint32_t t = 0; t < 4000; t += kDt) {
        r.target[3] = (t >= from_ms && t < to_ms) ? -deg * kDeg : 0.0f;
        s.trip = d.update(in(t < coast_ms), kDt);
        if (s.trip != Trip::kNone) {
            s.at = t;
            break;
        }
    }
    s.deferred = d.poseDeferred();
    return s;
}

void testStopGrace() {
    CHECK_EQ(Input{}.pose_grace_ms, 0u);
    CHECK(!Input{}.clock_coasting);
    {   // the robot's 2026-11-10 stop: 20 ticks over the limit from +80 ms, the clock there at
        // +500 ms. As flashed it trips; with the grace it does not, and says it would have
        const Stop off = stopRun(0, 500, 80, 480);
        CHECK(off.trip == Trip::kPose && off.at == 380u && !off.deferred);
        const Stop on = stopRun(600, 500, 80, 480);
        CHECK(on.trip == Trip::kNone && on.deferred);
        CHECK(!stopRun(600, 500, 80, 380).deferred);           // 15 ticks: would not have tripped
    }
    {   // the leg never comes back: 300 ms after the clock has arrived ...
        const Stop a = stopRun(600, 500, 0, 9999);
        CHECK(a.trip == Trip::kPose && a.at == 800u);
        // ... or after the bound, with a clock that never arrives
        const Stop b = stopRun(600, 99999, 0, 9999);
        CHECK(b.trip == Trip::kPose && b.at == 900u);
        // ... and 300 ms after the command ended when nothing coasts (standclock run / freeze)
        const Stop c = stopRun(600, 0, 0, 9999);
        CHECK(c.trip == Trip::kPose && c.at == 300u);
    }
    {   // the 2026-11-06 failure: back at the stand, then off it again from +1360 ms. Not delayed
        const Stop off = stopRun(0, 140, 1360, 9999, 90.0f);
        const Stop on = stopRun(flailguard::kPoseGraceMaxMs, 140, 1360, 9999, 90.0f);
        CHECK(off.trip == Trip::kPose && on.trip == Trip::kPose);
        CHECK_EQ(off.at, 1660u);
        CHECK_EQ(on.at, off.at);
    }
    {   // rate and tilt inside the grace: the same tick with and without it
        const Stop r0 = stopRun(0, 1000, 0, 200, 50.0f, 5.0f);
        const Stop r1 = stopRun(1000, 1000, 0, 200, 50.0f, 5.0f);
        CHECK(r0.trip == Trip::kRate && r1.trip == Trip::kRate && r0.at == r1.at);
        const Stop t0 = stopRun(0, 1000, 0, 200, 50.0f, 0.0f, 25.0f);
        const Stop t1 = stopRun(1000, 1000, 0, 200, 50.0f, 0.0f, 25.0f);
        CHECK(t0.trip == Trip::kTilt && t1.trip == Trip::kTilt && t0.at == t1.at && t1.at == 200u);
    }
    {   // chatter inside the grace
        Detector d;
        Rig r;
        r.stand_cmd = false;
        const auto tick = [&](int k) {
            for (int j = 0; j < kN; ++j) r.raw[j] = (k & 1 ? 0.15f : -0.15f);
            Input i = r.in();
            i.pose_grace_ms = 1000;
            i.clock_coasting = true;
            return d.update(i, kDt);
        };
        CHECK(tick(0) == Trip::kNone);
        r.stand_cmd = true;
        Trip got = Trip::kNone;
        for (int k = 1; k < 20 && got == Trip::kNone; ++k) got = tick(k);
        CHECK(got == Trip::kChatter);
    }
    {   // only a stop opens it: an armed stand with a running clock is judged as always, and a
        // closed grace does not open again when the clock moves
        Detector d;
        Rig r;
        r.target[3] = 50.0f * kDeg;
        Input i = r.in();
        i.pose_grace_ms = 1000;
        i.clock_coasting = true;
        for (int k = 0; k < 15; ++k) CHECK(d.update(i, kDt) == Trip::kNone);
        CHECK(d.update(i, kDt) == Trip::kPose);
        d.reset();
        i.stand_cmd = false;
        CHECK(d.update(i, kDt) == Trip::kNone);
        i.stand_cmd = true;
        i.clock_coasting = false;
        CHECK(d.update(i, kDt) == Trip::kNone);               // closed on this tick
        i.clock_coasting = true;
        for (int k = 1; k < 15; ++k) CHECK(d.update(i, kDt) == Trip::kNone);
        CHECK(d.update(i, kDt) == Trip::kPose);
    }
    {   // a dithering stick: one tick of walk, 700 ms of stand, the clock always coasting and the leg
        // off the stand throughout. The first stop spends the grace, one tick does not buy it back
        Detector d;
        Rig r;
        r.target[3] = 50.0f * kDeg;
        Input i = r.in();
        i.pose_grace_ms = 600;
        i.clock_coasting = true;
        uint32_t at = 0;
        for (uint32_t t = 0; t < 10000 && at == 0; t += kDt) {
            i.stand_cmd = t % 720 != 0;
            if (d.update(i, kDt) == Trip::kPose) at = t;
        }
        CHECK(at > 720u && at < 2 * 720u);
    }
    {   // stops after real walks each get the whole grace: 0.6 s of walk, a 500 ms closing step, ten times
        Detector d;
        Rig r;
        for (uint32_t t = 0; t < 10 * 1200; t += kDt) {
            const uint32_t u = t % 1200;
            r.stand_cmd = u >= 600;
            r.walking = u < 600;
            r.target[3] = u >= 600 && u < 1100 ? 50.0f * kDeg : 0.0f;
            Input i = r.in();
            i.pose_grace_ms = 600;
            i.clock_coasting = u >= 600 && u < 1100;
            CHECK(d.update(i, kDt) == Trip::kNone);
        }
        CHECK(d.poseDeferred());
    }
}

// HeadingHold (Tom 2026-11-06: "IMU feedback to keep the robot walking in a straight line"):
// the reference is the heading at the walk's start, advanced by the commanded turn; the
// correction opposes the error, clamped; nothing at a stand; quaternion yaw and wrap.
void testHeadingHold() {
    using flailguard::HeadingHold;
    const float dt = 0.02f, d2r = 1.0f / 57.29578f;
    HeadingHold h;                          // k 1.0, |wz| <= 0.5
    CHECK(h.update(0.3f, 0.0f, false, dt) == 0.0f);                 // stand: nothing
    CHECK(h.update(0.3f, 0.0f, true, dt) == 0.0f);                  // the walk begins at 0.3 rad
    CHECK_NEAR(h.update(0.3f + 10.0f * d2r, 0.0f, true, dt), -10.0f * d2r, 1e-5f);  // 10 deg left -> turn right
    CHECK_NEAR(h.update(0.3f - 20.0f * d2r, 0.0f, true, dt), 20.0f * d2r, 1e-5f);   // 20 deg right -> left
    CHECK_NEAR(h.update(0.3f + 80.0f * d2r, 0.0f, true, dt), -0.5f, 1e-6f);         // the 11-06 spin: clamped
    CHECK(h.update(1.0f, 0.0f, false, dt) == 0.0f && h.error() == 0.0f);           // the walk ends
    {   // a commanded turn: tracking it perfectly is no error
        HeadingHold t;
        float yaw = 0.0f;
        t.update(yaw, 0.5f, true, dt);
        for (int i = 0; i < 100; ++i) { yaw += 0.5f * dt; CHECK(fabsf(t.update(yaw, 0.5f, true, dt)) < 1e-3f); }
    }
    {   // wrap across +-pi
        HeadingHold t;
        t.update(3.1f, 0.0f, true, dt);
        CHECK_NEAR(t.update(-3.1f, 0.0f, true, dt), -(2.0f * 3.14159265f - 6.2f), 1e-3f);
    }
    {   // yaw of a quaternion: 30 deg about z
        const float a = 30.0f * d2r;
        const float q[4] = {cosf(a / 2), 0.0f, 0.0f, sinf(a / 2)};
        CHECK_NEAR(HeadingHold::yawOf(q), a, 1e-5f);
    }
}

void testWalkRecovery() {
    using flailguard::WalkRecovery;
    WalkRecovery::Config c;
    c.recent_ms = 2000; c.grace_ms = 2000; c.ramp_ms = 300;

    {   // stand only: holds
        WalkRecovery w(c);
        for (int i = 0; i < 100; ++i) w.tick(false, kDt);
        CHECK(w.judging());
        CHECK(!w.onTrip());
        CHECK(!w.standOverride());
        CHECK(w.overrideFrac() == 0.0f);
    }
    {   // a stand long after a walk: holds
        WalkRecovery w(c);
        for (int i = 0; i < 25; ++i) w.tick(true, kDt);
        for (int i = 0; i < 101; ++i) w.tick(false, kDt);   // 2020 ms of stand
        CHECK(!w.onTrip());
    }
    {   // the 11-05 case: the trip 200 ms after the stride command ended -> recovers
        WalkRecovery w(c);
        for (int i = 0; i < 100; ++i) w.tick(false, kDt);     // 2 s stand
        for (int i = 0; i < 33; ++i) w.tick(true, kDt);       // 0.667 s stride command
        for (int i = 0; i < 10; ++i) w.tick(false, kDt);      // 200 ms later
        CHECK(w.onTrip());
        CHECK(w.standOverride());
        CHECK(!w.judging());                                  // grace: the guard pauses
        // the ramp: monotonic, 0 -> 1 over 300 ms, then held at 1
        float prev = w.overrideFrac();
        CHECK(prev == 0.0f);
        bool ended = false;
        int ends = 0;
        for (int i = 1; i <= 150; ++i) {                      // 3 s
            w.tick(i < 20, kDt);                               // the link may still say "walk"
            const float f = w.overrideFrac();
            CHECK(f >= prev && f <= 1.0f);
            prev = f;
            if (i * static_cast<int>(kDt) >= 300) CHECK(f == 1.0f);
            if (w.graceJustEnded()) { ++ends; ended = true; CHECK(i * static_cast<int>(kDt) == 2000); }
            CHECK(w.judging() == (i * static_cast<int>(kDt) >= 2000));
        }
        CHECK(ended && ends == 1);
        CHECK(w.standOverride());                              // latched for the run
        CHECK(!w.onTrip());                                    // a second trip holds
        w.reset();                                             // a fresh run
        CHECK(!w.standOverride() && w.judging() && w.overrideFrac() == 0.0f);
        CHECK(!w.onTrip());                                    // no walk in this run yet
    }
    {   // ramp 0: the stand at once
        WalkRecovery::Config c0 = c; c0.ramp_ms = 0;
        WalkRecovery w(c0);
        w.tick(true, kDt);
        CHECK(w.onTrip());
        CHECK(w.overrideFrac() == 1.0f);
    }
}

}  // namespace

int main() {
    testTable();
    testQuietStand();
    testPose();
    testRate();
    testTilt();
    testChatter();
    testCriteriaMask();
    testRecording();
    testWalkRecovery();
    testWalkRate();
    testGraceLimits();
    testStopGrace();
    testHeadingHold();
    return testutil::report("test_flailguard");
}
