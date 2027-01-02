// fallguard::Detector -- the ONE fall detector both control paths run
// (ctrl_task.cpp with Motion::kPolicy, cli.cpp fallTick with Motion::kBench).
//
// The properties a downed robot depends on, asserted:
//   * the limits: 45 deg / 200 ms under the policy, 30 deg / 100 ms on the
//     bench, and the sim's episode end (linkproto::kFallUpZ, 66 deg) is NOT
//     what the hardware uses any more
//   * a short dip does not trip it; a gap in the attitude neither trips nor
//     clears anything
//   * recovery needs upright AND still, continuously, for the kPickup* rule
//     (25 deg, 1 rad/s, 1 s: a robot held in the hand or set down leaning)
//   * an armed-loop fall handed to the bench Detector (latch()) recovers by
//     the same pick-up rule -> autohome (the cross-core hand-over, modelled)
#include "fallguard/fallguard.h"

#include <math.h>

#include <initializer_list>

#include "../main/run_args.h"
#include "imu/imu.h"
#include "linkproto/protocol.h"
#include "test_util.h"

using fallguard::Detector;
using fallguard::Event;
using fallguard::Motion;

namespace {

constexpr uint32_t kDt = 20;   // ms per tick (ctrl 50 Hz; the bench house loop is 10-20 ms)

// up vector of a torso tilted `deg` about the body x axis (a roll)
void upAt(float deg, float up[3]) {
    const float r = deg / 57.29578f;
    up[0] = 0.0f;
    up[1] = -sinf(r);
    up[2] = cosf(r);
}

const float kStill[3] = {0.0f, 0.0f, 0.0f};

// Feed `ms` of a constant tilt; returns the first non-kNone event and the time it came
// (or kNone). `now` advances.
Event feed(Detector& d, Motion m, float deg, uint32_t ms, uint32_t& now, uint32_t* at = nullptr,
           const float* gyro = kStill, bool valid = true) {
    float up[3];
    upAt(deg, up);
    Event first = Event::kNone;
    for (uint32_t t = 0; t < ms; t += kDt) {
        const Event e = d.update(m, valid, up, gyro, now);
        if (e != Event::kNone && first == Event::kNone) {
            first = e;
            if (at) *at = now;
        }
        now += kDt;
    }
    return first;
}

void testLimitsTable() {
    CHECK_NEAR(fallguard::kPolicyLimits.fall_up_z, cos(45.0 / 57.29578), 1e-4);
    CHECK_EQ(fallguard::kPolicyLimits.debounce_ms, 200u);
    CHECK_NEAR(fallguard::kBenchLimits.fall_up_z, cos(30.0 / 57.29578), 1e-4);
    CHECK_EQ(fallguard::kBenchLimits.debounce_ms, 100u);
    CHECK_NEAR(fallguard::kPickupUpZ, cos(fallguard::kPickupTiltDeg / 57.29578), 1e-4);
    CHECK_NEAR(fallguard::kPickupTiltDeg, 25.0, 1e-6);   // below the 30 deg bench fall line
    CHECK_NEAR(fallguard::kPickupGyroRadS, 1.0, 1e-6);
    CHECK_EQ(fallguard::kPickupHoldMs, 1000u);
    // the hardware's armed line is tighter than the sim's episode end, which stays 0.4
    CHECK_NEAR(linkproto::kFallUpZ, 0.4, 1e-6);
    CHECK(fallguard::kPolicyLimits.fall_up_z > linkproto::kFallUpZ);
    CHECK(fallguard::kBenchLimits.fall_up_z > fallguard::kPolicyLimits.fall_up_z);
    CHECK(fallguard::limits(Motion::kPolicy).debounce_ms == 200u);
    CHECK(fallguard::limits(Motion::kBench).debounce_ms == 100u);
    float up[3];
    upAt(45.0f, up);
    CHECK_NEAR(fallguard::tiltDeg(up), 45.0, 1e-3);
    upAt(0.0f, up);
    CHECK_NEAR(fallguard::tiltDeg(up), 0.0, 1e-3);
}

void testPolicyTripsAt45After200ms() {
    Detector d;
    uint32_t now = 1000, at = 0;
    // 40 deg forever: inside the policy line (it would trip the bench one)
    CHECK(feed(d, Motion::kPolicy, 40.0f, 5000, now) == Event::kNone);
    CHECK(!d.fallen());
    // 50 deg: trips exactly once the run has lasted 200 ms
    const uint32_t t0 = now;
    CHECK(feed(d, Motion::kPolicy, 50.0f, 400, now, &at) == Event::kFell);
    CHECK(d.fallen());
    CHECK_EQ(at - t0, 200u);
    CHECK(d.fellIn() == Motion::kPolicy);
    CHECK_NEAR(d.fallTiltDeg(), 50.0, 0.01);
    CHECK_EQ(d.falls(), 1u);
    // latched: further tilt is no new event
    CHECK(feed(d, Motion::kPolicy, 80.0f, 1000, now) == Event::kNone);
    CHECK_EQ(d.falls(), 1u);
}

void testOldSimLineNoLongerNeeded() {
    // 60 deg (above kFallUpZ's 66) used to be "still walking" for the armed loop; now it is down.
    Detector d;
    uint32_t now = 0;
    CHECK(feed(d, Motion::kPolicy, 60.0f, 300, now) == Event::kFell);
}

void testBenchTripsAt30After100ms() {
    Detector d;
    uint32_t now = 0, at = 0;
    CHECK(feed(d, Motion::kBench, 28.0f, 3000, now) == Event::kNone);
    const uint32_t t0 = now;
    CHECK(feed(d, Motion::kBench, 35.0f, 300, now, &at) == Event::kFell);
    CHECK_EQ(at - t0, 100u);
    CHECK(d.fellIn() == Motion::kBench);
}

void testShortDipDoesNotTrip() {
    Detector d;
    uint32_t now = 0;
    for (int k = 0; k < 50; ++k) {
        CHECK(feed(d, Motion::kPolicy, 60.0f, 180, now) == Event::kNone);   // 9 ticks down
        CHECK(feed(d, Motion::kPolicy, 5.0f, 20, now) == Event::kNone);     // one tick up resets
    }
    CHECK(!d.fallen());
    Detector b;
    CHECK(feed(b, Motion::kBench, 40.0f, 80, now) == Event::kNone);
    CHECK(feed(b, Motion::kBench, 5.0f, 20, now) == Event::kNone);
    CHECK(feed(b, Motion::kBench, 40.0f, 80, now) == Event::kNone);
    CHECK(!b.fallen());
}

void testInvalidSampleNeitherTripsNorCompletes() {
    Detector d;
    uint32_t now = 0;
    // 160 ms down, then a gap, then 160 ms down: never 200 ms continuous
    CHECK(feed(d, Motion::kPolicy, 70.0f, 160, now) == Event::kNone);
    CHECK(feed(d, Motion::kPolicy, 70.0f, 100, now, nullptr, kStill, false) == Event::kNone);
    CHECK(feed(d, Motion::kPolicy, 70.0f, 160, now) == Event::kNone);
    CHECK(!d.fallen());
    // non-finite attitude counts as invalid
    float up[3] = {NAN, 0.0f, 0.1f};
    for (int k = 0; k < 50; ++k) {
        now += kDt;
        CHECK(d.update(Motion::kPolicy, true, up, kStill, now) == Event::kNone);
    }
    CHECK(!d.fallen());
    // and while fallen, a gap breaks the pick-up hold
    CHECK(feed(d, Motion::kPolicy, 70.0f, 300, now) == Event::kFell);
    CHECK(feed(d, Motion::kBench, 0.0f, fallguard::kPickupHoldMs - 100u, now) == Event::kNone);
    CHECK(feed(d, Motion::kBench, 0.0f, 40, now, nullptr, kStill, false) == Event::kNone);
    CHECK(feed(d, Motion::kBench, 0.0f, fallguard::kPickupHoldMs - 100u, now) == Event::kNone);
    uint32_t at = 0;
    const uint32_t t0 = now;
    CHECK(feed(d, Motion::kBench, 0.0f, 400, now, &at) == Event::kPickedUp);
    CHECK(at - t0 < 200u);
}

void testPickupNeedsUprightAndStill() {
    using namespace fallguard;
    constexpr uint32_t hold = kPickupHoldMs;
    Detector d;
    uint32_t now = 0, at = 0;
    CHECK(feed(d, Motion::kBench, 90.0f, 500, now) == Event::kFell);
    // lying there: nothing
    CHECK(feed(d, Motion::kBench, 90.0f, 5000, now) == Event::kNone);
    // carried upright but swinging (|w| 1.13 rad/s, over the limit): nothing
    const float swing[3] = {0.8f, 0.8f, 0.0f};
    CHECK(feed(d, Motion::kBench, 3.0f, 5000, now, nullptr, swing) == Event::kNone);
    // still but 26 deg off upright (past the line): nothing
    CHECK(feed(d, Motion::kBench, kPickupTiltDeg + 1.0f, 5000, now) == Event::kNone);
    // just under the hold, a wobble, then the hold restarts
    CHECK(feed(d, Motion::kBench, 4.0f, hold - 100, now) == Event::kNone);
    CHECK(feed(d, Motion::kBench, 4.0f, 20, now, nullptr, swing) == Event::kNone);
    const uint32_t t0 = now;
    CHECK(feed(d, Motion::kBench, 4.0f, 2 * hold, now, &at) == Event::kPickedUp);
    CHECK_EQ(at - t0, hold);
    CHECK(d.fallen());          // the caller clears once the home has started
    d.clear();
    CHECK(!d.fallen());
    CHECK(feed(d, Motion::kBench, 4.0f, 3000, now) == Event::kNone);
}

// 2026-11-11 bench fall 3: set down limp, leaning 20 deg, still. And a robot in the hand
// (0.8 rad/s) at 20 deg. Both must home; 26 deg or 1.2 rad/s must not.
void testPickupLeaningOrHandHeld() {
    using namespace fallguard;
    const float hand[3] = {0.8f, 0.0f, 0.0f};
    const float over[3] = {1.2f, 0.0f, 0.0f};
    Detector d;
    uint32_t now = 0;
    CHECK(feed(d, Motion::kBench, 90.0f, 500, now) == Event::kFell);
    CHECK(feed(d, Motion::kBench, 20.0f, 1100, now, nullptr, hand) == Event::kPickedUp);
    CHECK(feed(d, Motion::kBench, 26.0f, 3000, now, nullptr, hand) == Event::kNone);
    CHECK(feed(d, Motion::kBench, 20.0f, 3000, now, nullptr, over) == Event::kNone);
    CHECK(feed(d, Motion::kBench, 20.0f, 1100, now) == Event::kPickedUp);   // still, set down
}

void testPickupRepeatsWhileNotCleared() {
    // autohome off: the caller ignores kPickedUp, the latch stays, and it comes at most every kPickupHoldMs
    Detector d;
    uint32_t now = 0;
    CHECK(feed(d, Motion::kBench, 90.0f, 200, now) == Event::kFell);
    int n = 0;
    float up[3];
    upAt(0.0f, up);
    for (int k = 0; k < 500; ++k) n += d.update(Motion::kBench, true, up, kStill, now += kDt) == Event::kPickedUp;
    CHECK(n >= 9 && n <= 10);   // 10 s / 1 s
    CHECK(d.fallen());
}

void testClockWrap() {
    Detector d;
    uint32_t now = 0xFFFFFFFFu - 50u;
    CHECK(feed(d, Motion::kPolicy, 70.0f, 400, now) == Event::kFell);
}

// The cross-core hand-over, modelled: ctrl's Detector (kPolicy) trips, ctrl
// stores the tilt and bumps the counter (shared.h g_armed_falls) and benches
// the loop; housekeeping sees the new count, latches ITS Detector, and the
// bench pick-up rule then fires the autohome -- with nothing re-armed.
void testArmedFallHandsOverToBenchAutohome() {
    Detector ctrl, bench;
    uint32_t armed_falls = 0, seen = 0;
    float handed_tilt = 0.0f;
    bool mode_run = true, torque_on = true, homed = false;
    uint32_t now = 0;
    float up[3];
    // walking at 10 deg, then over to 55 deg
    for (int k = 0; k < 100; ++k) {
        const float deg = k < 50 ? 10.0f : 55.0f;
        upAt(deg, up);
        if (mode_run && !ctrl.fallen()) {
            if (ctrl.update(Motion::kPolicy, true, up, kStill, now) == Event::kFell) {
                handed_tilt = ctrl.fallTiltDeg();
                ++armed_falls;
                mode_run = false;           // g_mode_request = kBench
            }
        }
        if (ctrl.fallen()) torque_on = false;   // limp this very tick
        // housekeeping: the hand-over first (before the mode gate), then the bench Detector
        if (armed_falls != seen) {
            seen = armed_falls;
            bench.latch(Motion::kPolicy, handed_tilt);
        }
        if (!mode_run) {
            const Event e = bench.update(Motion::kBench, true, up, kStill, now);
            CHECK(e != Event::kFell);       // already latched: no second "fall"
        }
        now += kDt;
    }
    CHECK(!mode_run);
    CHECK(!torque_on);
    CHECK(bench.fallen());
    CHECK(bench.fellIn() == Motion::kPolicy);
    CHECK_NEAR(bench.fallTiltDeg(), 55.0, 0.01);
    CHECK_EQ(bench.falls(), 1u);
    // lying 3 s, then picked up and held upright and still
    for (int k = 0; k < 150; ++k) {
        upAt(85.0f, up);
        now += kDt;
        CHECK(bench.update(Motion::kBench, true, up, kStill, now) == Event::kNone);
    }
    for (int k = 0; k < 150 && !homed; ++k) {
        upAt(2.0f, up);
        now += kDt;
        if (bench.update(Motion::kBench, true, up, kStill, now) == Event::kPickedUp) {
            homed = true;                   // cli.cpp: homeAll(), then clear()
            bench.clear();
        }
    }
    CHECK(homed);
    CHECK(!bench.fallen());
    CHECK(!mode_run);                       // the recovery homes; it never arms
    // latch() is idempotent: a second hand-over while latched keeps the first numbers
    Detector b2;
    b2.latch(Motion::kPolicy, 50.0f);
    b2.latch(Motion::kBench, 80.0f);
    CHECK(b2.fellIn() == Motion::kPolicy);
    CHECK_NEAR(b2.fallTiltDeg(), 50.0, 1e-6);
    CHECK_EQ(b2.falls(), 1u);
}

// The armed loop's other ending, modelled the same way (ctrl_task.cpp, cli.cpp fallTick): the IMU goes
// silent, so the attitude stays what it was while the robot falls. Only the age says so.
void testSilentImuEndsTheRunAndStartsNoHome() {
    using imu::lost;
    CHECK(!lost(true, 0) && !lost(true, 6) && !lost(true, imu::kLostMs));
    CHECK(lost(true, imu::kLostMs + 1) && lost(true, 0xFFFFFFFFu) && lost(false, 0));
    // the stub: no time of its own, but it answers every read, which is what the sampler counts
    imu::StubImu stub;
    imu::Sample smp;
    uint32_t last_ok = 0;
    for (uint32_t t = 0; t < 1000000; t += 4) {
        if (stub.read(smp)) last_ok = t;
        if (lost(smp.valid, t - last_ok)) { CHECK(false); break; }
    }
    CHECK_EQ(smp.t_us, 0u);

    Detector ctrl, bench;
    float up[3];
    upAt(3.0f, up);                             // frozen here, upright and still
    uint32_t now = 0, ended = 0;
    for (; now <= 2000 && !ctrl.fallen(); now += kDt) {
        const uint32_t age = now > 1000 ? now - 1000 : 0;      // dead from t = 1 s
        CHECK(ctrl.update(Motion::kPolicy, true, up, kStill, now) == Event::kNone);   // blind
        if (lost(true, age)) {
            ctrl.latch(Motion::kPolicy, fallguard::tiltDeg(up));
            bench.latch(Motion::kPolicy, ctrl.fallTiltDeg(), false);
            ended = now;
        }
    }
    CHECK_EQ(ended, 1120u);                     // the first tick past the limit
    for (int k = 0; k < 250; ++k, now += kDt) { // silent for 5 s, then back with the attitude it had
        CHECK(bench.update(Motion::kBench, k >= 250 / 2, up, kStill, now) == Event::kNone);
    }
    CHECK(bench.fallen());                      // locked until a person clears it
    bench.clear();
    bench.latch(Motion::kPolicy, 50.0f);        // a later, ordinary fall recovers as ever
    CHECK(feed(bench, Motion::kBench, 3.0f, 1200, now) == Event::kPickedUp);
}

// The attitude starts afresh only after a silence the armed loop has seen, whatever its phase to the IMU's.
void testReseedOnlyAfterASeenSilence() {
    int carried = 0;
    for (uint32_t gap = 4; gap <= 400; ++gap) {
        for (uint32_t phase = 0; phase < kDt; ++phase) {        // the last good read at 0, the next at `gap`
            bool ended = false;
            for (uint32_t t = phase; t < gap; t += kDt) ended |= imu::lost(true, t);
            if (imu::reseed(5000000 + gap * 1000ull, 5000000)) CHECK(ended);
            carried += gap > imu::kLostMs && !ended;
        }
    }
    CHECK(carried > 0);                         // such gaps exist: the two limits cannot be one
    CHECK(!imu::reseed(105000, 0) && imu::reseed(200000, 0));
    // a second reader finished after this one looked at the clock: no silence
    CHECK(!imu::reseed(5000000, 5000000) && !imu::reseed(4999999, 5000000) && !imu::reseed(4999000, 5000000));
}

// A guard trips while the IMU is already dying but not yet past the limit: an ordinary latch. The bench
// then sees the silence, or only that the answers have not been steady since, and drops the pick-up rule.
void testSilenceAfterAFallStopsTheAutohome() {
    using imu::steady;
    CHECK(steady(true, 4, imu::kSteadyMs) && !steady(true, 4, imu::kSteadyMs - 1));
    CHECK(!steady(true, imu::kLostMs + 1, 5000) && !steady(false, 0, 5000));
    for (const uint32_t seen_from : {0u, 400u}) {         // the bench looks all along / only once it is back
        Detector bench;
        CHECK(!bench.noPickup());                         // nothing latched: nothing to drop
        uint32_t last_ok = 0, since = 0, now = 0;
        bool have = false;
        float up[3];
        upAt(3.0f, up);
        int news = 0, homes = 0;
        for (; now < 8000; now += 4) {                    // dead from 3000 to 3300, latched at 3060
            if (now < 3000 || now >= 3300) {
                since = imu::steadySince(have, last_ok, since, now);
                have = true;
                last_ok = now;
            }
            if (now == 3060) bench.latch(Motion::kPolicy, 50.0f);
            if (now < 3060 + seen_from || now % kDt) continue;
            const bool ok = !imu::lost(have, now - last_ok);
            if (!steady(have, now - last_ok, last_ok - since)) news += bench.noPickup();
            homes += bench.update(Motion::kBench, ok, up, kStill, now) == Event::kPickedUp;
        }
        CHECK_EQ(news, 1);
        CHECK_EQ(homes, 0);
        CHECK_EQ(since, 3300u);                           // no arm before 4300
        bench.clear();
        bench.latch(Motion::kPolicy, 50.0f);
        CHECK(feed(bench, Motion::kBench, 3.0f, 1200, now) == Event::kPickedUp);
    }
    CHECK_EQ(imu::steadySince(true, 0xFFFFFFF0u, 7u, 4u), 7u);         // over the clock's wrap
    CHECK_EQ(imu::steadySince(true, 0xFFFFFFF0u, 7u, 200u), 200u);
}

// The gate every arm passes: the stub needs its own force, and that force lets nothing else through.
void testArmCheck() {
    using imu::ArmCheck;
    using imu::armCheck;
    constexpr uint32_t kOk = imu::kSteadyMs, kOld = imu::kLostMs + 1;
    CHECK(armCheck(false, false, true, 4, kOk) == ArmCheck::kOk);
    CHECK(armCheck(true, false, true, 0, kOk) == ArmCheck::kStub);      // however well it answers
    CHECK(armCheck(true, false, false, 0, 0) == ArmCheck::kStub);
    CHECK(armCheck(true, true, true, 0, kOk) == ArmCheck::kOk);
    for (const bool forced : {false, true}) {                           // a real IMU: the force is no help
        CHECK(armCheck(false, forced, false, 0, 0) == ArmCheck::kNoSample);
        CHECK(armCheck(false, forced, true, kOld, 9000) == ArmCheck::kSilent);
        CHECK(armCheck(false, forced, true, 4, kOk - 1) == ArmCheck::kJustBack);
    }
    // ... and the words that ask for it
    const auto parse = [](std::initializer_list<const char*> w) {
        return robot::parseRun(static_cast<int>(w.size()), w.begin());
    };
    const auto is = [](const robot::RunArgs& a, bool ok, bool force, bool stub) {
        return a.ok == ok && (!ok || (a.force == force && a.stub == stub));
    };
    CHECK(is(parse({"run"}), true, false, false));
    CHECK(is(parse({"run", "force"}), true, true, false));              // the calibration's force: not the stub's
    CHECK(is(parse({"run", "stub", "force"}), true, false, true));
    CHECK(is(parse({"run", "force", "stub", "force"}), true, true, true));
    CHECK(!parse({"run", "stub"}).ok && !parse({"run", "force", "stub"}).ok && !parse({"run", "force", "force"}).ok);
    CHECK(!parse({"run", "stub", "force", "x"}).ok && !parse({"run", "forec"}).ok);
}

// A hold (a soft stop, a flail trip) whose IMU dies: limp once, latched, no home by itself, even when the IMU
// comes back level and still. Without the silence the hold stays, and a fall in it is the bench guard's.
void testSilentImuEndsAHold() {
    Detector bench;
    float up[3];
    upAt(3.0f, up);
    bool torque = true;
    uint32_t limp_at = 0;
    int homes = 0;
    // housekeeping; one read that times out (120 ms, at 500), then silent from 1000 to 3000
    for (uint32_t now = 0; now < 6000; now += 10) {
        const uint32_t age = now > 1000 && now < 3000 ? now - 1000 : now > 500 && now <= 620 ? now - 500 : 0;
        homes += bench.update(Motion::kBench, !imu::lost(true, age), up, kStill, now) == Event::kPickedUp;
        if (torque && bench.silentInHold(imu::lostInHold(true, age), 3.0f)) {
            torque = false;
            limp_at = now;
        }
    }
    CHECK(imu::lost(true, 120) && !imu::lostInHold(true, imu::kReseedMs) && imu::lostInHold(false, 0));
    CHECK_EQ(limp_at, 1160u);
    CHECK(!torque && bench.fallen() && bench.fellIn() == Motion::kBench);
    CHECK_EQ(homes, 0);
    CHECK(!bench.silentInHold(true, 3.0f));                  // latched already: no second release
    bench.clear();
    CHECK(!bench.silentInHold(false, 3.0f) && !bench.fallen());
    uint32_t now = 0;
    CHECK(feed(bench, Motion::kBench, 40.0f, 200, now) == Event::kFell);
}

// An IMU that answers with the same numbers: the driver's check, the sampler's age and the armed loop, over
// every phase of the three clocks. Seen within 140 ms of the last new numbers (+ one 4 ms read), never before 120.
void testFrozenImuIsLost() {
    for (const int stuck : {0, 1, 2}) {                      // the accelerometer, the gyro, both
        for (uint32_t t0 = 1000; t0 < 1004; ++t0) {
            for (uint32_t phase = 0; phase < kDt; ++phase) {
                imu::FrozenCheck fc;
                uint32_t last_ok = 0, ended = 0;
                for (uint32_t t = 0; t < 1300 && !ended; ++t) {
                    if (t % 4 == 0) {
                        const float live = static_cast<float>(t / 4 % 3), dead = static_cast<float>(t0 / 4 % 3);
                        const float a = t > t0 && stuck != 1 ? dead : live, g = t > t0 && stuck != 0 ? dead : live;
                        const float acc[3] = {0.1f, a, 9.8f}, gyro[3] = {g, 0.0f, 0.0f};
                        if (!fc.update(acc, gyro, 1000ull * t)) last_ok = t;
                    }
                    if (t % kDt == phase && imu::lost(true, t - last_ok)) ended = t;
                }
                CHECK(ended > t0 + 116 && ended <= t0 + 144);
            }
        }
    }
    // what a still robot does: the same numbers now and then, three samples running at most, or a slow part
    imu::FrozenCheck fc;
    const float g[3] = {0.0f, 0.0f, 0.0f};
    for (uint32_t t = 0; t < 4000; t += 4) {
        const float v = static_cast<float>(t / 20 % 2), gy[3] = {v, 0.0f, 0.0f}, a[3] = {0.0f, v, 9.8f};
        CHECK(!fc.update(a, gy, 1000ull * t));               // new numbers every 20 ms only
    }
    // the first new numbers after a silence are good at once
    const float a1[3] = {1.0f, 2.0f, 3.0f}, a2[3] = {1.0f, 2.0f, 3.1f}, g2[3] = {0.1f, 0.0f, 0.0f};
    CHECK(!fc.update(a1, g, 5000000) && !fc.update(a2, g2, 9000000));
    CHECK(!fc.update(a2, g2, 8999000));                      // a second reader's clock, a moment behind
}

void testCandidateMs() {
    Detector d;
    uint32_t now = 0;
    CHECK_EQ(d.candidateMs(now), 0u);
    feed(d, Motion::kPolicy, 50.0f, 100, now);
    CHECK_EQ(d.candidateMs(now), 100u);
    CHECK(fallguard::eventName(Event::kFell)[0] == 'f');
    CHECK(fallguard::motionName(Motion::kPolicy)[0] == 'p');
}

}  // namespace

int main() {
    testLimitsTable();
    testPolicyTripsAt45After200ms();
    testOldSimLineNoLongerNeeded();
    testBenchTripsAt30After100ms();
    testShortDipDoesNotTrip();
    testInvalidSampleNeitherTripsNorCompletes();
    testPickupNeedsUprightAndStill();
    testPickupLeaningOrHandHeld();
    testPickupRepeatsWhileNotCleared();
    testClockWrap();
    testArmedFallHandsOverToBenchAutohome();
    testSilentImuEndsTheRunAndStartsNoHome();
    testSilenceAfterAFallStopsTheAutohome();
    testReseedOnlyAfterASeenSilence();
    testArmCheck();
    testSilentImuEndsAHold();
    testFrozenImuIsLost();
    testCandidateMs();
    return testutil::report("fallguard");
}
