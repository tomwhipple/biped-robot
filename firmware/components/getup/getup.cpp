#include "getup/getup.h"

#include <math.h>

#include "imu/imu.h"

namespace getup {

namespace {

constexpr float kRadToDeg = 57.2957795f;

float clip(float v, float lo, float hi) { return v < lo ? lo : (v > hi ? hi : v); }

bool finite4(const float q[4]) {
    return isfinite(q[0]) && isfinite(q[1]) && isfinite(q[2]) && isfinite(q[3]);
}

// Degrees between two directions; 180 for a zero vector (it matches nothing).
float angleDeg(const float a[3], const float b[3]) {
    const float n = sqrtf((a[0] * a[0] + a[1] * a[1] + a[2] * a[2]) *
                          (b[0] * b[0] + b[1] * b[1] + b[2] * b[2]));
    if (!(n > 0.0f)) return 180.0f;
    return acosf(clip((a[0] * b[0] + a[1] * b[1] + a[2] * b[2]) / n, -1.0f, 1.0f)) * kRadToDeg;
}

}  // namespace

const char* eventName(Event e) {
    switch (e) {
        case Event::kNone: return "none";
        case Event::kStood: return "standing";
        case Event::kOffReference: return "off the reference";
        case Event::kNotUp: return "not up at the end of the reference";
        case Event::kNotFollowing: return "joints not following their goals";
    }
    return "?";
}

Start startPose(const float g[3]) {
    if (g[0] > kLyingGx) return Start::kSupine;
    if (g[0] < -kLyingGx) return Start::kProne;
    return Start::kNone;
}

Start Player::begin(const Reference& ref, const float quat[4]) {
    stop();
    if (ref.frames <= 0 || ref.joints > kMaxJoints || !ref.q || !ref.gravity || !finite4(quat)) {
        return Start::kNone;
    }
    float g[3];
    imu::projectedGravityFromQuaternion(quat[0], quat[1], quat[2], quat[3], g);
    const Start s = startPose(g);
    if (s == Start::kNone) return s;
    ref_ = &ref;
    k_ = s == Start::kProne ? ref.prone_start : 0;
    // Lying, the torso's z axis is within 30 deg of level, so its heading is well defined.
    float z[3];
    imu::upFromQuaternion(quat[0], quat[1], quat[2], quat[3], z);
    const float turn = (s == Start::kProne ? ref.heading_prone : ref.heading_supine) - atan2f(z[1], z[0]);
    turn_c_ = cosf(turn);
    turn_s_ = sinf(turn);
    return s;
}

Event Player::sense(bool valid, const float quat[4], uint32_t dt_ms) {
    if (!ref_ || stood_) return Event::kNone;
    const bool late = ended();
    if (late) late_ms_ += dt_ms;
    if (valid && finite4(quat)) {
        float g[3];
        imu::projectedGravityFromQuaternion(quat[0], quat[1], quat[2], quat[3], g);
        const bool standing = k_ >= ref_->stand_from && g[2] > kStandUpZ;
        up_ticks_ = standing ? up_ticks_ + 1 : 0;
        if (up_ticks_ >= kStandTicks) {
            stood_ = true;
            return Event::kStood;
        }
        off_deg_ = angleDeg(g, ref_->gravity + k_ * 3);
        off_ms_ = off_deg_ > kGuard.off_deg ? off_ms_ + dt_ms : 0;
        if (off_ms_ >= kGuard.off_ms) return Event::kOffReference;
    } else {
        up_ticks_ = 0;
        off_ms_ = 0;
    }
    return late && late_ms_ >= kGuard.late_ms ? Event::kNotUp : Event::kNone;
}

Event Player::track(const float* goal, const float* q, const bool* fresh, uint32_t dt_ms) {
    if (!ref_ || stood_) return Event::kNone;
    joints_off_ = 0;
    for (int j = 0; j < ref_->joints; ++j) {
        silent_ms_[j] = fresh[j] ? 0 : silent_ms_[j] + dt_ms;
        // written so that a NaN counts as off
        const bool near_goal = fabsf(goal[j] - q[j]) * kRadToDeg <= kGuard.joint_deg;
        if (!near_goal || silent_ms_[j] >= kGuard.silent_ms) ++joints_off_;
    }
    joints_ms_ = joints_off_ >= kGuard.joints ? joints_ms_ + dt_ms : 0;
    return joints_ms_ >= kGuard.joints_ms ? Event::kNotFollowing : Event::kNone;
}

float Player::phase() const {
    if (!ref_) return 0.0f;
    if (stood_) return 1.0f;
    return clip(static_cast<float>(k_) / static_cast<float>(ref_->frames), 0.0f, 1.0f);
}

void Player::up(const float quat[4], float out[3]) const {
    float z[3];
    imu::upFromQuaternion(quat[0], quat[1], quat[2], quat[3], z);
    out[0] = turn_c_ * z[0] - turn_s_ * z[1];
    out[1] = turn_s_ * z[0] + turn_c_ * z[1];
    out[2] = z[2];
}

void Player::target(const float* action, float* out) const {
    if (!ref_) return;
    const float* q = ref_->q + k_ * ref_->joints;
    for (int j = 0; j < ref_->joints; ++j) {
        out[j] = clip(q[j] + ref_->residual * clip(action[j], -1.0f, 1.0f), ref_->lo[j], ref_->hi[j]);
    }
}

void Player::advance() {
    if (ref_ && k_ < ref_->frames - 1) ++k_;
}

}  // namespace getup
