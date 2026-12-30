// getup::Player -- the reference player and the guard of a get-up policy (#454).
//
// On a small made-up reference, the same in every build:
//   * the start is read off the attitude (back, front, neither) and a front start begins at its frame
//   * target = reference + residual * action, the action clipped to +-1 and the sum to the stops; the
//     last frame is held; the phase is frame / frames, 1 once standing
//   * the up vector comes out in the trained start's heading, whatever the robot's
//   * standing needs the reference's pelvis up and 25 ticks upright in a row
//   * the guard trips on 1 s off the reference or 2 s past its end without standing, not on less, not
//     on a gap in the attitude, and never after standing
//   * the joint rule trips on enough joints off their goals for the hold, not on one fewer, not on a
//     broken run; a short gap in the replies is judged on the last reading, a long silence counts as off
// On a build that carries a reference: the generated table's own properties.
// The policy itself, on the plant: sim/sil/test_sil_getup.py.
#include "getup/deployed.h"
#include "getup/getup.h"

#include <math.h>

#include "imu/imu.h"
#include "test_util.h"

using getup::Event;
using getup::Player;
using getup::Start;

namespace {

constexpr uint32_t kDt = 20;
constexpr float kPi = 3.14159265f;

struct Quat { float v[4]; };

// heading about world z, then pitch about the torso's y (90 deg: face down, -90: on the back)
Quat lying(float pitch_deg, float heading = 0.0f) {
    const float a = pitch_deg * kPi / 360.0f, h = 0.5f * heading;
    return {{cosf(h) * cosf(a), -sinf(h) * sinf(a), cosf(h) * sinf(a), sinf(h) * cosf(a)}};
}

// 200 frames, 2 joints: from the back to upright over frames 0..100, pelvis up from frame 80.
constexpr int kN = 200;
float g_q[kN][2];
float g_g[kN][3];
const float kLo[2] = {-1.0f, -0.5f}, kHi[2] = {1.0f, 0.5f};

getup::Reference makeRef() {
    for (int k = 0; k < kN; ++k) {
        const float pitch = k < 100 ? -90.0f + 0.9f * static_cast<float>(k) : 0.0f;
        const Quat p = lying(pitch);
        imu::projectedGravityFromQuaternion(p.v[0], p.v[1], p.v[2], p.v[3], g_g[k]);
        g_q[k][0] = 0.004f * static_cast<float>(k);
        g_q[k][1] = 0.45f;
    }
    getup::Reference r;
    r.frames = kN;
    r.joints = 2;
    r.residual = 0.15f;
    r.q = &g_q[0][0];
    r.gravity = &g_g[0][0];
    r.lo = kLo;
    r.hi = kHi;
    r.prone_start = 30;
    r.stand_from = 80;
    r.heading_supine = kPi;      // the made-up starts at heading 0: z axis along -x on the back,
    r.heading_prone = 0.0f;      // +x on the front
    return r;
}

void testStart(const getup::Reference& ref) {
    Player p;
    CHECK(!p.running());
    CHECK(p.begin(ref, lying(-90.0f).v) == Start::kSupine);
    CHECK(p.running());
    CHECK_EQ(p.frame(), 0);
    CHECK(p.begin(ref, lying(90.0f).v) == Start::kProne);
    CHECK_EQ(p.frame(), 30);
    CHECK(p.begin(ref, lying(-65.0f).v) == Start::kSupine);   // 25 deg off flat
    CHECK(p.begin(ref, lying(-50.0f).v) == Start::kNone);     // propped up
    CHECK(!p.running());
    CHECK(p.begin(ref, lying(0.0f).v) == Start::kNone);       // upright
    const float side[4] = {sqrtf(0.5f), sqrtf(0.5f), 0.0f, 0.0f};
    CHECK(p.begin(ref, side) == Start::kNone);
    const float bad[4] = {NAN, 0.0f, 0.0f, 0.0f};
    CHECK(p.begin(ref, bad) == Start::kNone);
    CHECK(p.begin(getup::Reference{}, lying(-90.0f).v) == Start::kNone);
}

void testTargetAndPhase(const getup::Reference& ref) {
    Player p;
    CHECK(p.begin(ref, lying(-90.0f).v) == Start::kSupine);
    float out[2];
    for (int k = 0; k < kN + 20; ++k) {
        const int f = k < kN ? k : kN - 1;
        CHECK_EQ(p.frame(), f);
        CHECK_NEAR(p.phase(), static_cast<float>(f) / static_cast<float>(kN), 1e-6);
        const float a[2] = {-0.5f, 0.0f};
        p.target(a, out);
        CHECK_NEAR(out[0], g_q[f][0] - 0.075f, 1e-6);
        CHECK_NEAR(out[1], 0.45f, 1e-6);
        const float big[2] = {-7.0f, 7.0f};
        p.target(big, out);
        CHECK_NEAR(out[0], g_q[f][0] - 0.15f, 1e-6);
        CHECK_NEAR(out[1], 0.5f, 0.0);               // the stop
        CHECK_EQ(p.ended(), f == kN - 1);
        p.advance();
    }
}

void testHeading(const getup::Reference& ref) {
    for (float h = -3.0f; h < 3.1f; h += 0.7f) {
        Player p;
        CHECK(p.begin(ref, lying(-80.0f, h).v) == Start::kSupine);
        for (float pitch = -80.0f; pitch < 200.0f; pitch += 20.0f) {     // through and past vertical
            float up[3], want[3];
            const Quat w = lying(pitch);
            imu::upFromQuaternion(w.v[0], w.v[1], w.v[2], w.v[3], want);
            p.up(lying(pitch, h).v, up);
            for (int i = 0; i < 3; ++i) CHECK_NEAR(up[i], want[i], 1e-5);
        }
    }
}

// Follow the reference's own attitude, `off` deg away from it, from frame 0; the first event after
// kStood is ignored. Returns the first event and its tick.
Event follow(Player& p, const getup::Reference& ref, float off, int ticks, int* at) {
    CHECK(p.begin(ref, lying(-90.0f).v) == Start::kSupine);
    for (int k = 1; k <= ticks; ++k) {
        p.advance();
        const float pitch = p.frame() < 100 ? -90.0f + 0.9f * static_cast<float>(p.frame()) : 0.0f;
        const Event e = p.sense(true, lying(pitch + off).v, kDt);
        if (e != Event::kNone) {
            *at = k;
            return e;
        }
    }
    return Event::kNone;
}

void testStanding(const getup::Reference& ref) {
    Player p;
    int at = 0;
    CHECK(follow(p, ref, 0.0f, 400, &at) == Event::kStood);
    // past stand_from (80), upright within 25.8 deg from frame 72 on: 25 ticks from frame 80
    CHECK_EQ(at, 80 + getup::kStandTicks - 1);
    CHECK(p.stood());
    CHECK_NEAR(p.phase(), 1.0, 0.0);
    // the guard is silent from here: whatever happens is the fall guard's
    for (int i = 0; i < 300; ++i) CHECK(p.sense(true, lying(90.0f).v, kDt) == Event::kNone);
    CHECK(p.stood());
}

void testGuard(const getup::Reference& ref) {
    Player p;
    int at = 0;
    // 40 deg off all the way (never within the standing line): not off the reference, but not up
    CHECK(follow(p, ref, 40.0f, 1000, &at) == Event::kNotUp);
    CHECK_EQ(at, kN - 1 + static_cast<int>(getup::kGuard.late_ms / kDt) - 1);
    CHECK_NEAR(p.offDeg(), 40.0, 0.1);
    // 50 deg off: 1 s
    CHECK(follow(p, ref, 50.0f, 1000, &at) == Event::kOffReference);
    CHECK_EQ(at, static_cast<int>(getup::kGuard.off_ms / kDt));
    // 0.9 s off, then back, and a gap in the attitude: neither trips
    CHECK(p.begin(ref, lying(-90.0f).v) == Start::kSupine);
    for (int round = 0; round < 5; ++round) {
        for (int i = 0; i < 45; ++i) CHECK(p.sense(true, lying(0.0f).v, kDt) == Event::kNone);
        CHECK(p.sense(round % 2 == 0, lying(round % 2 == 0 ? -90.0f : 0.0f).v, kDt) == Event::kNone);
    }
}

// The joint rule, on a reference of 6 joints (track() reads only the count).
constexpr int kJ = 6;
static_assert(getup::kGuard.joints >= 3 && getup::kGuard.joints <= kJ, "the cases below");

struct Joints {
    float goal[kJ] = {};
    float q[kJ] = {};
    bool fresh[kJ] = {true, true, true, true, true, true};
};

// `ticks` ticks of the same joints; the first event's tick (1-based), 0 for none.
int hold(Player& p, const Joints& s, int ticks) {
    for (int i = 1; i <= ticks; ++i) {
        if (p.track(s.goal, s.q, s.fresh, kDt) == Event::kNotFollowing) return i;
    }
    return 0;
}

void testFollowing(const getup::Reference& two) {
    static const float q6[kJ] = {}, lo6[kJ] = {-3, -3, -3, -3, -3, -3}, hi6[kJ] = {3, 3, 3, 3, 3, 3};
    getup::Reference ref = two;
    ref.joints = kJ;
    ref.q = q6;
    ref.lo = lo6;
    ref.hi = hi6;
    const float* back = &g_g[0][0];
    CHECK(getup::startPose(back) == Start::kSupine);
    const float off = (getup::kGuard.joint_deg + 1.0f) * kPi / 180.0f;
    const float near_goal = (getup::kGuard.joint_deg - 1.0f) * kPi / 180.0f;
    const int trip_ticks = static_cast<int>(getup::kGuard.joints_ms / kDt);
    const int silent_ticks = static_cast<int>(getup::kGuard.silent_ms / kDt);
    const int n = getup::kGuard.joints;
    Player p;
    Joints s;
    CHECK_EQ(hold(p, s, 10), 0);                              // not running: nothing to judge
    CHECK(p.begin(ref, lying(-90.0f).v) == Start::kSupine);

    // every joint just inside the limit, for ever
    for (float& g : s.goal) g = near_goal;
    CHECK_EQ(hold(p, s, 500), 0);
    CHECK_EQ(p.jointsOff(), 0);
    // one joint fewer than the rule wants, however far off: a dead servo, a joint the floor holds
    for (int j = 0; j < n - 1; ++j) s.goal[j] = 2.0f;
    CHECK_EQ(hold(p, s, 500), 0);
    CHECK_EQ(p.jointsOff(), n - 1);
    // one more: exactly the hold, either sign
    s.goal[n - 1] = -off;
    CHECK_EQ(hold(p, s, 500), trip_ticks);
    CHECK_EQ(p.jointsOff(), n);

    // almost the hold, one good tick, again: no trip
    CHECK(p.begin(ref, lying(-90.0f).v) == Start::kSupine);
    Joints good;
    for (int round = 0; round < 5; ++round) {
        CHECK_EQ(hold(p, s, trip_ticks - 1), 0);
        CHECK_EQ(hold(p, good, 1), 0);
    }

    // missing replies. A gap shorter than silent_ms is judged on the last reading: it neither starts a
    // run nor breaks one.
    Joints lost;
    for (bool& f : lost.fresh) f = false;
    CHECK(p.begin(ref, lying(-90.0f).v) == Start::kSupine);
    for (int round = 0; round < 20; ++round) {
        CHECK_EQ(hold(p, lost, silent_ticks - 1), 0);
        CHECK_EQ(p.jointsOff(), 0);
        CHECK_EQ(hold(p, good, 1), 0);
    }
    Joints lost_off = s;
    for (bool& f : lost_off.fresh) f = false;
    CHECK_EQ(hold(p, s, trip_ticks - 5), 0);
    CHECK_EQ(hold(p, lost_off, 5), 5);                        // off before the gap, off in it
    // servos that stay silent count as off, though the last reading was good: silent_ms, then the hold
    CHECK(p.begin(ref, lying(-90.0f).v) == Start::kSupine);
    CHECK_EQ(hold(p, lost, 500), silent_ticks + trip_ticks - 1);
    // ... but too few of them do not end the get-up
    CHECK(p.begin(ref, lying(-90.0f).v) == Start::kSupine);
    Joints few;
    for (int j = 0; j < n - 1; ++j) few.fresh[j] = false;
    CHECK_EQ(hold(p, few, 500), 0);
    CHECK_EQ(p.jointsOff(), n - 1);
    // a reading that is no number is not a joint at its goal
    CHECK(p.begin(ref, lying(-90.0f).v) == Start::kSupine);
    Joints nan;
    for (float& v : nan.q) v = NAN;
    CHECK_EQ(hold(p, nan, 500), trip_ticks);

    // a fresh start forgets the run; once standing the rule is silent
    CHECK(p.begin(ref, lying(-90.0f).v) == Start::kSupine);
    CHECK_EQ(hold(p, s, trip_ticks - 1), 0);
    CHECK(p.begin(ref, lying(-90.0f).v) == Start::kSupine);
    CHECK_EQ(hold(p, s, trip_ticks - 1), 0);
    int at = 0;
    CHECK(follow(p, ref, 0.0f, 400, &at) == Event::kStood);
    CHECK_EQ(hold(p, s, 500), 0);

    // more joints than the player can watch: refused
    ref.joints = getup::kMaxJoints + 1;
    CHECK(p.begin(ref, lying(-90.0f).v) == Start::kNone);
}

void testDeployed() {
    const getup::Reference& r = getup::kReference;
#ifdef OBS_RISE_REF
    CHECK(getup::kFitted);
    CHECK_EQ(r.joints, obs::kNumJoints);
    CHECK(r.frames > 0 && r.residual > 0.0f);
    CHECK(getup::startPose(r.gravity) == Start::kSupine);
    CHECK(getup::startPose(r.gravity + 3 * r.prone_start) == Start::kProne);
    CHECK(r.stand_from > r.prone_start && r.stand_from < r.frames - getup::kStandTicks);
    CHECK(r.gravity[3 * (r.frames - 1) + 2] > getup::kStandUpZ);    // it ends standing
    for (int k = 0; k < r.frames; ++k) {
        for (int j = 0; j < r.joints; ++j) {
            const float q = r.q[k * r.joints + j];
            CHECK(q >= r.lo[j] && q <= r.hi[j]);
        }
    }
#else
    CHECK(!getup::kFitted);
    CHECK(getup::kStand == obs::kJointDefault);
    Player p;
    CHECK(p.begin(r, lying(-90.0f).v) == Start::kNone);
#endif
}

}  // namespace

int main() {
    const getup::Reference ref = makeRef();
    testStart(ref);
    testTargetAndPhase(ref);
    testHeading(ref);
    testStanding(ref);
    testGuard(ref);
    testFollowing(ref);
    testDeployed();
    CHECK(getup::eventName(Event::kNotUp)[0] == 'n');
    CHECK(getup::eventName(Event::kNotFollowing)[0] == 'j');
    CHECK(getup::failed(Event::kOffReference) && getup::failed(Event::kNotUp) && getup::failed(Event::kNotFollowing));
    CHECK(!getup::failed(Event::kNone) && !getup::failed(Event::kStood));
    return testutil::report("getup");
}
