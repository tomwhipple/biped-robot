// The leg odometry (components/legodom, issue #88), pinned to link/leg_odom.py.
//
// The inputs are leg_odom.golden_inputs(), recomputed here: a made-up walk that lifts each foot, turns
// through +-pi, tilts and loads the hips. The table is every 5th row of leg_odom.golden(), which Python
// computes in double; the float32 law must land within kTol of it after 100 ticks of accumulating.
// tests/test_leg_odom.py asserts the table equals golden(), so drift on either side fails a test.
//
// Below that, main/leg_odom_feed.h: what the firmware's loops hand the estimator (a LEG_ODOM=1 image).
#include "legodom/legodom.h"

#include <math.h>

#include "../main/leg_odom_feed.h"
#include "flailguard/heading_hold.h"
#include "imu/fusion.h"
#include "imu/imu.h"
#include "test_util.h"

using legodom::LegOdom;
using legodom::Pose;

namespace {

constexpr int kTicks = 100;
constexpr int kEvery = 5;
constexpr double kTol = 5e-6;       // m, rad (glibc's float32 stays within 2e-6)
// BEGIN GOLDEN TABLE (x, y, yaw, share after ticks 5, 10, ...)
constexpr float kGolden[kTicks / kEvery][4] = {
    {-0.0030794949f, -0.0078131345f, 0.032f, 0.0f},
    {-0.0173557742f, -0.00939833002f, 0.072f, 0.0f},
    {-0.0356870692f, -0.0113423659f, 0.112f, 0.0f},
    {-0.0522395034f, -0.0131187772f, 0.152f, 0.0f},
    {-0.0608881638f, -0.00994334883f, 0.192f, 0.460169375f},
    {-0.061455138f, -0.00117330992f, 0.232f, 1.0f},
    {-0.0620386026f, -0.000803615117f, 0.272f, 1.0f},
    {-0.0636445957f, -0.00133241315f, 0.312f, 1.0f},
    {-0.0645176713f, -0.00231650661f, 0.352f, 1.0f},
    {-0.0620123255f, -0.00574181994f, 0.392f, 0.566184447f},
    {-0.0603782233f, -0.016594796f, 0.432f, 0.0f},
    {-0.0729102431f, -0.0236143028f, 0.472f, 0.0f},
    {-0.0890374406f, -0.0325434209f, 0.512f, 0.0f},
    {-0.103591475f, -0.0406254255f, 0.552f, 0.0f},
    {-0.112793989f, -0.0410686093f, 0.592f, 0.460169375f},
    {-0.116731421f, -0.0332116587f, 0.632f, 1.0f},
    {-0.117412793f, -0.0330983591f, 0.672f, 1.0f},
    {-0.118686087f, -0.0342108175f, 0.712f, 1.0f},
    {-0.119107019f, -0.0354572192f, 0.752f, 1.0f},
    {-0.115465563f, -0.0376365141f, 0.792f, 0.566184447f},
};
// END GOLDEN TABLE

struct Input {
    float q[legodom::kNumJoints];
    float quat[4];
    float load[legodom::kNumJoints];
};

// leg_odom.golden_inputs(), tick k.
Input goldenInput(int k) {
    const double p = 2.0 * 3.14159265358979323846 * k / 50.0, s = sin(p), c = cos(p);
    const double left = fmax(0.0, s), right = fmax(0.0, -s);     // the foot in the air
    const double q[legodom::kNumJoints] = {
        0.10 * s + 0.02, -0.35 - 0.30 * right + 0.08 * c, -0.70 - 0.60 * right, -0.35 - 0.30 * right - 0.08 * c,
        0.10 * s - 0.02, -0.35 - 0.30 * left - 0.08 * c,  -0.70 - 0.60 * left,  -0.35 - 0.30 * left + 0.08 * c,
        0.05 * c,        -0.04 * c,                       -0.10 * s,            -0.09 * s};
    const double a = 0.02 * s, b = 0.015 * c, d = 0.5 * (3.0 + 0.008 * k);     // half the roll, pitch, yaw
    const double cr = cos(a), sr = sin(a), cp = cos(b), sp = sin(b), cy = cos(d), sy = sin(d);
    const double quat[4] = {cr * cp * cy + sr * sp * sy, sr * cp * cy - cr * sp * sy,
                            cr * sp * cy + sr * cp * sy, cr * cp * sy - sr * sp * cy};
    Input in{};
    for (int i = 0; i < legodom::kNumJoints; ++i) in.q[i] = static_cast<float>(q[i]);
    for (int i = 0; i < 4; ++i) in.quat[i] = static_cast<float>(quat[i]);
    in.load[0] = static_cast<float>(-0.2 * left);
    in.load[4] = static_cast<float>(0.2 * right);
    return in;
}

void testGolden() {
    LegOdom o;
    for (int k = 0; k < kTicks; ++k) {
        const Input in = goldenInput(k);
        const Pose p = o.step(in.q, in.quat, in.load);
        if (k % kEvery != kEvery - 1) continue;
        const float* g = kGolden[k / kEvery];
        CHECK_NEAR(p.x, g[0], kTol);
        CHECK_NEAR(p.y, g[1], kTol);
        CHECK_NEAR(p.yaw, g[2], kTol);
        CHECK_NEAR(o.share(), g[3], 1e-4);      // the share is a slope of 1 over 6 mm: float32 shows there
    }
}

// The first tick after a reset takes the stance and moves nothing, wherever the reset put the pose.
void testReset() {
    LegOdom o;
    const Input a = goldenInput(0), b = goldenInput(20);
    o.step(a.q, a.quat, a.load);
    o.step(b.q, b.quat, b.load);
    o.reset({1.0f, -2.0f, 0.5f});
    const Pose p = o.step(a.q, a.quat, a.load);
    CHECK(p.x == 1.0f && p.y == -2.0f && p.yaw == 0.5f);
    // the same tick again: standing still is no motion, bit for bit
    const Pose q = o.step(a.q, a.quat, a.load);
    CHECK_NEAR(q.x, 1.0, 1e-7);
    CHECK_NEAR(q.y, -2.0, 1e-7);
    CHECK_NEAR(q.yaw, 0.5, 1e-7);
}

// The hip's load moves the sole sideways by flex x load x the leg below the hip roll axis.
void testFlex() {
    Input in{};                                 // every joint at zero, no load
    const float level[4] = {1.0f, 0.0f, 0.0f, 0.0f};
    legodom::Config rigid;
    rigid.flex = 0.0f;
    LegOdom o, r(rigid);
    o.step(in.q, level, in.load);
    r.step(in.q, level, in.load);
    in.load[0] = in.load[4] = 0.1f;             // both hips give way to the same side: the torso went the other way
    const float a = 0.067f, leg = 0.050f + 0.110f + 0.110f + 0.058f + 0.01836f;
    const float dy = leg * sinf(a);
    const Pose p = o.step(in.q, level, in.load);
    CHECK_NEAR(p.y, -dy, 1e-4);
    CHECK_NEAR(p.x, 0.0, 1e-6);
    CHECK_NEAR(r.step(in.q, level, in.load).y, 0.0, 1e-7);
}

// Soles under min_span apart, or crossed, do not say where the weight is: half each. (The same hip rolls as
// tests/test_leg_odom.py; without the rule the first two would be all on the right and all on the left foot.)
void testNarrowFeet() {
    const float level[4] = {1.0f, 0.0f, 0.0f, 0.0f};
    const float rolls[3][2] = {{-0.12f, 0.20f}, {-0.20f, 0.12f}, {-0.20f, 0.25f}};     // left, right: 10, 10, -34 mm
    for (const auto& r : rolls) {
        Input in{};
        in.q[4] = r[0];
        in.q[0] = r[1];
        LegOdom o;
        o.step(in.q, level, in.load);
        CHECK(o.share() == 0.5f);
    }
}

// One reading that is not a number: the pose holds for that tick, and the walk ends where it would have.
void testNotANumber() {
    const float bads[2] = {NAN, INFINITY};
    for (int where = 0; where < legodom::kNumJoints + 4 + 2; ++where) {
        LegOdom o, clean;
        for (int k = 0; k < 12; ++k) {
            Input in = goldenInput(k);
            if (k != 6) clean.step(in.q, in.quat, in.load);     // the clean walk just lacks that tick
            const Pose was = o.pose();
            const float bad = bads[where % 2];
            if (k == 6) {
                if (where < legodom::kNumJoints) in.q[where] = bad;
                else if (where < legodom::kNumJoints + 4) in.quat[where - legodom::kNumJoints] = bad;
                else in.load[where == legodom::kNumJoints + 4 ? 0 : 4] = bad;
            }
            const Pose p = o.step(in.q, in.quat, in.load);
            if (k == 6) CHECK(p.x == was.x && p.y == was.y && p.yaw == was.yaw);
            CHECK(o.held() == (k == 6));
        }
        const Pose a = o.pose(), b = clean.pose();
        CHECK(a.x == b.x && a.y == b.y && a.yaw == b.yaw && o.share() == clean.share());
        CHECK(fabsf(a.x) > 0.001f);
    }
}

// ---- the loops' side (main/leg_odom_feed.h)

// The bench SYNC READ's shape: one slot per fitted servo, in bus order. Mixed directions and zeros, as on
// the robot, so a sign or an offset taken from the wrong place shows.
struct Wire {
    obs::Calibration cal;
    int bus[obs::kNumBusJoints];
    scsbus::Feedback fb[obs::kNumBusJoints] = {};
    bool ok[obs::kNumBusJoints];
    float quat[4] = {1.0f, 0.0f, 0.0f, 0.0f};
    robot::odom::Reading r;

    explicit Wire(int nfit) {
        for (int b = 0; b < obs::kNumBusJoints; ++b) {
            bus[b] = b;
            ok[b] = true;
            cal.dir[b] = static_cast<int8_t>(b % 3 == 0 ? -1 : 1);
            cal.zero_steps[b] = 2048 + 13 * b - 70;
        }
        r.nfit = nfit;
        r.fit_bus = bus;
        r.fb = fb;
        r.ok = ok;
        r.cal = &cal;
        r.quat = quat;
        r.imu_valid = true;
    }
    Wire(const Wire&) = delete;
    Wire& operator=(const Wire&) = delete;

    void set(const Input& in) {
        for (int b = 0; b < legodom::kNumJoints; ++b) {
            fb[b].position = cal.zero_steps[b] + static_cast<int>(lrintf(in.q[b] * 4096.0f / 6.2831853f)) * cal.dir[b];
            fb[b].load = static_cast<int>(lrintf(in.load[b] * 1000.0f)) * cal.dir[b];
        }
        for (int i = 0; i < 4; ++i) quat[i] = in.quat[i];
    }
};

// Through ticks, directions and zeros the walk is golden()'s, to the encoder's step (1.5 mrad over a 0.35 m leg).
void testFeedGolden() {
    Wire w(obs::kNumBusJoints);                 // the neck and the arms in the read too: ignored
    for (int b = legodom::kNumJoints; b < obs::kNumBusJoints; ++b) w.fb[b].position = 4000;
    robot::odom::Feed f;
    for (int k = 0; k < kTicks; ++k) {
        w.set(goldenInput(k));
        const Pose p = f.tick(w.r);
        if (k % kEvery != kEvery - 1) continue;
        const float* g = kGolden[k / kEvery];
        CHECK_NEAR(p.x, g[0], 1.5e-3);
        CHECK_NEAR(p.y, g[1], 1.5e-3);
        CHECK_NEAR(p.yaw, g[2], kTol);
    }
    CHECK_EQ(f.ticks(), kTicks);
    CHECK_EQ(f.held(), 0);
    f.reset();
    CHECK_EQ(f.ticks(), 0);
    const Pose p = f.tick(w.r);
    CHECK(p.x == 0.0f && p.y == 0.0f && p.yaw == 0.0f);
}

// Whatever makes a reading unusable holds the pose for that tick, and the walk ends where the same walk
// without that tick ends: a silent servo (its last position is still in the buffer), one that is not
// fitted, no IMU, and an attitude the sampler stopped refreshing.
void testFeedHolds() {
    for (int bad = 0; bad < 5; ++bad) {
        Wire w(legodom::kNumJoints);
        robot::odom::Feed f, clean;
        for (int k = 0; k < 12; ++k) {
            w.set(goldenInput(k));
            if (k != 6) clean.tick(w.r);
            const Pose was = f.odom().pose();
            if (k == 6) {
                if (bad == 0) w.ok[3] = false;
                if (bad == 1) w.ok[11] = false;
                if (bad == 2) w.r.nfit = legodom::kNumJoints - 1;
                if (bad == 3) w.r.imu_valid = false;
                if (bad == 4) w.r.imu_age_us = robot::odom::kImuStaleUs;
            }
            const Pose p = f.tick(w.r);
            if (k == 6) CHECK(p.x == was.x && p.y == was.y && p.yaw == was.yaw);
            w.ok[3] = w.ok[11] = w.r.imu_valid = true;
            w.r.nfit = legodom::kNumJoints;
            w.r.imu_age_us = k % 2 ? 4000 : -4000;      // armed, the sample is younger than the tick's start
        }
        const Pose a = f.odom().pose(), b = clean.odom().pose();
        CHECK(a.x == b.x && a.y == b.y && a.yaw == b.yaw);
        CHECK(fabsf(a.x) > 0.001f);
        CHECK_EQ(f.held(), 1);
        CHECK_EQ(f.ticks(), 12);
        CHECK_EQ(clean.held(), 0);
    }
}

// The yaw's axis and sign, from the gyro on: the driver's own fusion fed a left turn of a level body (+z, up)
// and a right one. The odometry's yaw turns by the same angle the same way, and agrees with the armed loop's
// heading hold, which steers on the same quaternion.
void testFeedYawSign() {
    Wire w(legodom::kNumJoints);
    for (int b = 0; b < legodom::kNumJoints; ++b) w.fb[b].position = w.cal.zero_steps[b];
    const float turns[2] = {0.5f, -0.5f};               // rad/s, 1 s of it
    for (const float turn : turns) {
        imu::Fusion fus;
        const float accel[3] = {0.0f, 0.0f, 9.80665f};
        const float gyro[3] = {0.0f, 0.0f, turn};
        fus.alignTo(accel);
        robot::odom::Feed f;
        fus.quat(w.quat);
        const float h0 = flailguard::HeadingHold::yawOf(w.quat);
        f.tick(w.r);
        for (int k = 0; k < 250; ++k) {
            fus.updateRate(gyro, accel, 0.004f);        // the sampler's period
            if (k % 5 != 4) continue;                   // ... and the loop's
            fus.quat(w.quat);
            f.tick(w.r);
        }
        CHECK_NEAR(f.odom().pose().yaw, turn, 1e-3);
        CHECK_NEAR(f.odom().pose().yaw, flailguard::HeadingHold::yawOf(w.quat) - h0, 1e-6);
    }
}

// What the link's frame says of it (linkproto/leg_pose.h): nothing before the first reading, the origin after it,
// the reading's age while readings are unusable, another epoch after a reset or a restart.
void testLinkPose() {
    using robot::odom::linkPose;
    Wire w(legodom::kNumJoints);
    robot::odom::Feed f;
    robot::odom::SampleSlot slot;
    robot::odom::Sample s;
    CHECK(slot.read(s) && !s.valid);
    CHECK(!linkPose(s, 40, 5000, 9).valid && linkPose(s, 40, 5000, 9).epoch == 40);
    w.r.imu_valid = false;                              // a tick that used nothing is still no pose
    f.tick(w.r, 20000);
    CHECK(!f.sample().valid);
    w.r.imu_valid = true;
    w.set(goldenInput(0));
    f.tick(w.r, 40000);
    linkproto::LegPose p = linkPose(f.sample(), 40, 43900, 9);
    CHECK(p.valid && p.x == 0.0f && p.y == 0.0f && p.yaw == 0.0f && p.age_ms == 3 && p.t_us == 9 && p.epoch == 40);
    w.set(goldenInput(20));
    f.tick(w.r, 60000);
    w.ok[3] = false;
    f.tick(w.r, 80000);
    slot.publish(f.sample());
    CHECK(slot.read(s));
    p = linkPose(s, 40, 80000, 0);
    CHECK(p.valid && p.age_ms == 20 && p.x == f.odom().pose().x && p.y == f.odom().pose().y && p.x != 0.0f);
    CHECK_EQ(linkPose(s, 40, 59000, 0).age_ms, 0);      // the link's task read its clock before that tick
    CHECK_EQ(linkPose(s, 40, 60000 + 65534999, 0).age_ms, 65534);
    CHECK_EQ(linkPose(s, 40, 60000 + int64_t{3600} * 1000000, 0).age_ms, linkproto::kLegPoseAgeMax);
    f.reset();
    CHECK(!f.sample().valid && linkPose(f.sample(), 40, 90000, 0).epoch == 41);
    CHECK_EQ(linkPose(f.sample(), 0xFFFFFFFFu, 90000, 0).epoch, 0);
}

}  // namespace

int main() {
    testLinkPose();
    testFeedGolden();
    testFeedHolds();
    testFeedYawSign();
    testGolden();
    testReset();
    testFlex();
    testNarrowFeet();
    testNotANumber();
    return testutil::report("legodom");
}
