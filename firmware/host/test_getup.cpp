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
    testDeployed();
    CHECK(getup::eventName(Event::kNotUp)[0] == 'n');
    return testutil::report("getup");
}
