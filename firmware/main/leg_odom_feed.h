// From a tick's raw reading to the leg odometry's inputs, and the estimator behind it. Pure (no clock,
// no globals, no IDF), so host/test_legodom.cpp and the SIL library (host/sil_odom.cpp) run the code the
// robot runs. The runtime half is leg_odom.cpp; the contract is leg_odom.h.
#pragma once
#include <atomic>
#include <math.h>
#include <stdint.h>

#include "leg_odom.h"
#include "legodom/legodom.h"
#include "linkproto/leg_pose.h"

namespace robot {
namespace odom {

// The sampler reads the IMU every 4 ms. An attitude this old is a stalled sensor, and 0.1 s is already
// several degrees of a quick turn.
constexpr int64_t kImuStaleUs = 100000;

// What the link's frame is made of (linkproto/leg_pose.h): the pose after a tick, whole.
struct Sample {
    legodom::Pose pose{0.0f, 0.0f, 0.0f};
    int64_t t_us = 0;       // the last reading the pose used, on esp_timer's clock
    uint32_t resets = 0;    // resets applied since boot
    bool valid = false;     // a reading was used since the last reset
};

class Feed {
  public:
    void reset() {
        odo_.reset();
        ticks_ = held_ = 0;
        used_us_ = 0;
        ++resets_;
    }

    // t0_us: the tick's start, esp_timer's clock.
    const legodom::Pose& tick(const Reading& r, int64_t t0_us = 0) {
        // Every input starts as "not a number", which is what holds the pose (legodom.h step): a servo
        // that is not fitted or did not answer stays so. Its last angle is no reading.
        float q[legodom::kNumJoints], load[legodom::kNumJoints], quat[4];
        for (float& v : q) v = NAN;
        for (float& v : load) v = NAN;
        for (float& v : quat) v = NAN;
        for (int k = 0; k < r.nfit; ++k) {
            const int b = r.fit_bus[k];
            if (b >= legodom::kNumJoints || !r.ok[k]) continue;      // bus 12-16: the neck and the arms
            q[b] = obs::busStepsToAngle(b, r.fb[k].position, *r.cal);
            // register 60: 0.1 % of full duty in the servo's own sense; the joint's is dir times that
            load[b] = 0.001f * static_cast<float>(r.fb[k].load) * static_cast<float>(r.cal->dir[b]);
        }
        if (r.imu_valid && r.imu_age_us < kImuStaleUs) {
            for (int i = 0; i < 4; ++i) quat[i] = r.quat[i];
        }
        ++ticks_;
        odo_.step(q, quat, load);
        if (odo_.held()) {
            ++held_;
        } else {
            used_us_ = t0_us;
        }
        return odo_.pose();
    }

    const legodom::LegOdom& odom() const { return odo_; }
    uint32_t ticks() const { return ticks_; }
    uint32_t held() const { return held_; }
    Sample sample() const { return {odo_.pose(), used_us_, resets_, ticks_ > held_}; }

  private:
    legodom::LegOdom odo_;
    uint32_t ticks_ = 0, held_ = 0, resets_ = 0;
    int64_t used_us_ = 0;
};

// The newest Sample, from the ticking loop to the link's tasks. JointPose's shape (joint_pose.h), for its
// reason: a frame must not carry one tick's x beside another's y, or the old epoch beside the new pose.
class SampleSlot {
  public:
    void publish(const Sample& s) {
        const uint32_t n = seq_.load(std::memory_order_relaxed);
        slot_[(n + 1u) & 1u] = s;
        seq_.store(n + 1u, std::memory_order_release);
    }
    // The newest sample, a default one (no pose) before the first publish. False: the writer overran the
    // copy four times running, and there is nothing honest to send this time.
    bool read(Sample& out) const {
        for (int attempt = 0; attempt < 4; ++attempt) {
            const uint32_t n = seq_.load(std::memory_order_acquire);
            const Sample s = slot_[n & 1u];
            if (seq_.load(std::memory_order_acquire) == n) {
                out = s;
                return true;
            }
        }
        return false;
    }

  private:
    Sample slot_[2] = {};
    std::atomic<uint32_t> seq_{0};
};

// The frame's content. boot_id is the flight recorder's (random per boot), so a restart of the board is a
// new epoch as well as a reset is. utc_us: s.t_us as wall time, 0 = not synced.
inline linkproto::LegPose linkPose(const Sample& s, uint32_t boot_id, int64_t now_us, uint64_t utc_us) {
    linkproto::LegPose p;
    p.epoch = boot_id + s.resets;
    if (!s.valid) return p;
    p.valid = true;
    p.t_us = utc_us;
    const int64_t age_ms = (now_us - s.t_us) / 1000;
    p.age_ms = age_ms <= 0 ? uint16_t{0}
               : age_ms >= linkproto::kLegPoseAgeMax ? linkproto::kLegPoseAgeMax
                                                     : static_cast<uint16_t>(age_ms);
    p.x = s.pose.x;
    p.y = s.pose.y;
    p.yaw = s.pose.yaw;
    return p;
}

}  // namespace odom
}  // namespace robot
