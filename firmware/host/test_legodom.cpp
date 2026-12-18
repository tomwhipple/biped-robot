// The leg odometry (components/legodom, issue #88), pinned to link/leg_odom.py.
//
// The inputs are leg_odom.golden_inputs(), recomputed here: a made-up walk that lifts each foot, turns
// through +-pi, tilts and loads the hips. The table is every 5th row of leg_odom.golden(), which Python
// computes in double; the float32 law must land within kTol of it after 100 ticks of accumulating.
// tests/test_leg_odom.py asserts the table equals golden(), so drift on either side fails a test.
#include "legodom/legodom.h"

#include <math.h>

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
        }
        const Pose a = o.pose(), b = clean.pose();
        CHECK(a.x == b.x && a.y == b.y && a.yaw == b.yaw && o.share() == clean.share());
        CHECK(fabsf(a.x) > 0.001f);
    }
}

}  // namespace

int main() {
    testGolden();
    testReset();
    testFlex();
    testNarrowFeet();
    testNotANumber();
    return testutil::report("legodom");
}
