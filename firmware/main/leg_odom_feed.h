// From a tick's raw reading to the leg odometry's inputs, and the estimator behind it. Pure (no clock,
// no globals, no IDF), so host/test_legodom.cpp and the SIL library (host/sil_odom.cpp) run the code the
// robot runs. The runtime half is leg_odom.cpp; the contract is leg_odom.h.
#pragma once
#include <math.h>
#include <stdint.h>

#include "leg_odom.h"
#include "legodom/legodom.h"

namespace robot {
namespace odom {

// The sampler reads the IMU every 4 ms. An attitude this old is a stalled sensor, and 0.1 s is already
// several degrees of a quick turn.
constexpr int64_t kImuStaleUs = 100000;

class Feed {
  public:
    void reset() {
        odo_.reset();
        ticks_ = held_ = 0;
    }

    const legodom::Pose& tick(const Reading& r) {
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
        if (odo_.held()) ++held_;
        return odo_.pose();
    }

    const legodom::LegOdom& odom() const { return odo_; }
    uint32_t ticks() const { return ticks_; }
    uint32_t held() const { return held_; }

  private:
    legodom::LegOdom odo_;
    uint32_t ticks_ = 0, held_ = 0;
};

}  // namespace odom
}  // namespace robot
