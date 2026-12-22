// Leg odometry: the planar pose (x, y, yaw) from the joint angles, the IMU and the hip servos' load (#88).
//
// The twin of link/leg_odom.py, which says how it works and what it assumes; how good it is against the
// overhead tag tracker: docs/design-v6/2026-12-18-leg-odometry.md. In one line: the loaded sole stands still,
// so the torso moves by minus the sole's motion as seen from the torso.
//
// Pure: no clock, no globals, no heap. float32; 38 sin / cos and 2 atan2 a tick. Header only.
// host/test_legodom.cpp pins it to leg_odom.golden(). The firmware's loops run it through
// main/leg_odom.h, in a LEG_ODOM=1 image only: the default image does not contain it.
#pragma once
#include <math.h>

namespace legodom {

// The joint order of `q` and `load`: the first 12 bus joints (obs/bus_map.h kBusJointNames).
inline constexpr int kNumJoints = 12;

// The as-built leg, m (leg_odom.py has the same numbers; tests/test_leg_odom.py holds both to the plant).
inline constexpr float kHipY = 0.042f;        // torso origin -> hip yaw axis, outboard
inline constexpr float kYawRoll = 0.04511f;   // yaw axis -> roll axis -> pitch axis -> knee -> ankle -> ankle roll
inline constexpr float kRollPitch = 0.050f;
inline constexpr float kThigh = 0.110f;
inline constexpr float kShin = 0.110f;
inline constexpr float kAnkleRoll = 0.058f;
inline constexpr float kSoleX = 0.010f;       // ankle roll axis -> centre of the sole's contact face
inline constexpr float kSoleY = 0.0185f;      // (outboard)
inline constexpr float kSoleZ = -0.01836f;

struct Config {
    float flex = 0.67f;         // rad at the hip roll link per full servo load (play and flex past the encoder)
    float band_lo = 0.25f;      // the weight moves over this part of the way from the right sole to the left
    float band_hi = 0.75f;
    float lift_lo = 0.006f;     // m: a sole this much higher than the other is leaving the floor ...
    float lift_hi = 0.012f;     // ... and is off it
    float min_span = 0.02f;     // m: soles closer together than this do not say where the weight is
};

struct Vec3 {
    float x, y, z;
};

struct Pose {
    float x, y, yaw;            // m, m, rad; the yaw is not wrapped
};

inline Vec3 rotX(float a, const Vec3& p) {
    const float c = cosf(a), s = sinf(a);
    return {p.x, c * p.y - s * p.z, s * p.y + c * p.z};
}

inline Vec3 rotY(float a, const Vec3& p) {
    const float c = cosf(a), s = sinf(a);
    return {c * p.x + s * p.z, p.y, -s * p.x + c * p.z};
}

inline Vec3 rotZ(float a, const Vec3& p) {
    const float c = cosf(a), s = sinf(a);
    return {c * p.x - s * p.y, s * p.x + c * p.y, p.z};
}

// The centre of the sole's contact face in the torso frame, m. side: +1 left, -1 right.
inline Vec3 legFk(float yaw, float roll, float pitch, float knee, float ankle, float ankle_roll, float side) {
    Vec3 p = rotX(ankle_roll, {kSoleX, kSoleY * side, kSoleZ});
    p = rotY(ankle, {p.x, p.y, p.z - kAnkleRoll});
    p = rotY(-knee, {p.x, p.y, p.z - kShin});
    p = rotY(pitch, {p.x, p.y, p.z - kThigh});
    p = rotX(roll, {p.x, p.y, p.z - kRollPitch});
    p = rotZ(yaw, {p.x, p.y, p.z - kYawRoll});
    return {p.x, p.y + kHipY * side, p.z};
}

// quat: body -> world, (w, x, y, z), as imu::Sample.
inline float yawOf(const float quat[4]) {
    const float w = quat[0], x = quat[1], y = quat[2], z = quat[3];
    return atan2f(2.0f * (x * y + w * z), 1.0f - 2.0f * (y * y + z * z));
}

// A torso-frame vector in the heading frame: turned by the attitude, its yaw taken out.
inline Vec3 toHeading(const float quat[4], float yaw, const Vec3& p) {
    const float w = quat[0], x = quat[1], y = quat[2], z = quat[3];
    const Vec3 v = {
        (1.0f - 2.0f * (y * y + z * z)) * p.x + 2.0f * (x * y - w * z) * p.y + 2.0f * (x * z + w * y) * p.z,
        2.0f * (x * y + w * z) * p.x + (1.0f - 2.0f * (x * x + z * z)) * p.y + 2.0f * (y * z - w * x) * p.z,
        2.0f * (x * z - w * y) * p.x + 2.0f * (y * z + w * x) * p.y + (1.0f - 2.0f * (x * x + y * y)) * p.z};
    return rotZ(-yaw, v);
}

inline float wrap(float a) { return atan2f(sinf(a), cosf(a)); }

// 0 at and below lo, 1 at and above hi, linear between.
inline float ramp(float x, float lo, float hi) {
    const float u = (x - lo) / (hi - lo);
    return u < 0.0f ? 0.0f : (u > 1.0f ? 1.0f : u);
}

class LegOdom {
  public:
    LegOdom() = default;
    explicit LegOdom(const Config& c) : cfg_(c) {}

    void reset(const Pose& at = {0.0f, 0.0f, 0.0f}) {
        pose_ = at;
        share_ = 0.5f;
        started_ = false;
        held_ = false;
    }

    // One control tick. q: rad, load: share of the servo's full torque (+-1, the joint's sign), both in bus
    // order; quat: the IMU's fused attitude at that tick. The first tick after a reset only takes the stance.
    // A joint, attitude or hip load that is not a number: the pose holds for this tick. The soles of the last
    // good tick stay, so the next good one takes up the motion in between.
    const Pose& step(const float q[kNumJoints], const float quat[4], const float load[kNumJoints]) {
        bool ok = isfinite(load[0]) && isfinite(load[4]);
        for (int i = 0; i < kNumJoints; ++i) ok = ok && isfinite(q[i]);
        for (int i = 0; i < 4; ++i) ok = ok && isfinite(quat[i]);
        held_ = !ok;
        if (!ok) return pose_;
        const float imu_yaw = yawOf(quat);
        const Vec3 left = toHeading(quat, imu_yaw,
                                    legFk(q[9], q[4] + cfg_.flex * load[4], q[5], q[6], q[7], q[11], 1.0f));
        const Vec3 right = toHeading(quat, imu_yaw,
                                     legFk(q[8], q[0] + cfg_.flex * load[0], q[1], q[2], q[3], q[10], -1.0f));
        const float on_left = shareOf(left, right);
        if (started_) {
            const float yaw1 = pose_.yaw + wrap(imu_yaw - imu_yaw_);
            const float w = 0.5f * (on_left + share_);
            const Vec3 l0 = rotZ(pose_.yaw, left_), l1 = rotZ(yaw1, left);
            const Vec3 r0 = rotZ(pose_.yaw, right_), r1 = rotZ(yaw1, right);
            pose_.x += w * (l0.x - l1.x) + (1.0f - w) * (r0.x - r1.x);
            pose_.y += w * (l0.y - l1.y) + (1.0f - w) * (r0.y - r1.y);
            pose_.yaw = yaw1;
        }
        left_ = left;
        right_ = right;
        imu_yaw_ = imu_yaw;
        share_ = on_left;
        started_ = true;
        return pose_;
    }

    const Pose& pose() const { return pose_; }
    float share() const { return share_; }      // the left foot's share of the weight at the last tick
    bool held() const { return held_; }         // the last tick had a reading that is not a number

  private:
    float shareOf(const Vec3& left, const Vec3& right) const {
        const float span = left.y - right.y;
        float s = span > cfg_.min_span ? ramp(-right.y / span, cfg_.band_lo, cfg_.band_hi) : 0.5f;
        const float dz = left.z - right.z;
        s *= 1.0f - ramp(dz, cfg_.lift_lo, cfg_.lift_hi);                       // the left sole is in the air
        return s + (1.0f - s) * ramp(-dz, cfg_.lift_lo, cfg_.lift_hi);          // the right one is
    }

    Config cfg_{};
    Pose pose_{0.0f, 0.0f, 0.0f};
    Vec3 left_{0.0f, 0.0f, 0.0f};       // the soles at the last tick, heading frame
    Vec3 right_{0.0f, 0.0f, 0.0f};
    float imu_yaw_ = 0.0f;
    float share_ = 0.5f;
    bool started_ = false;
    bool held_ = false;
};

}  // namespace legodom
