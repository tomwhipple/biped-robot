// The leg odometry as the firmware's loops run it (main/leg_odom_feed.h: raw servo feedback, the
// calibration, the IMU sample) behind a small C boundary, so sim/sil/test_leg_odom_sil.py drives the
// robot's own path with a simulated walk and a recorded one.
#include <string.h>

#include "../main/leg_odom_feed.h"

namespace {

struct Odom {
    robot::odom::Feed feed;
    obs::Calibration cal;
    int64_t t0_us = 0;       // the last tick's start: 20 ms apart
};

}  // namespace

extern "C" {

// zero, dir: the calibration of the 12 leg joints, bus order
void* sil_odom_new(const int32_t* zero12, const int32_t* dir12) {
    Odom* o = new Odom();
    for (int b = 0; b < legodom::kNumJoints; ++b) {
        o->cal.zero_steps[b] = zero12[b];
        o->cal.dir[b] = static_cast<int8_t>(dir12[b]);
    }
    return o;
}

void sil_odom_free(void* h) { delete static_cast<Odom*>(h); }

void sil_odom_reset(void* h) { static_cast<Odom*>(h)->feed.reset(); }

// One tick: register 56 (ticks) and register 60 (0.1 % of full duty, the servo's own sign) of the 12 leg
// servos in bus order, bit b of ok_mask = servo b answered; the fused attitude (w x y z) and its age.
// out4 = x, y (m), yaw (rad), the left foot's share. Returns the ticks held since the reset.
uint32_t sil_odom_tick(void* h, const int32_t* pos12, const int32_t* load12, uint32_t ok_mask,
                       const float* quat4, int imu_valid, int32_t imu_age_us, float* out4) {
    Odom* o = static_cast<Odom*>(h);
    int bus[legodom::kNumJoints];
    bool ok[legodom::kNumJoints];
    scsbus::Feedback fb[legodom::kNumJoints] = {};
    for (int b = 0; b < legodom::kNumJoints; ++b) {
        bus[b] = b;
        ok[b] = ((ok_mask >> b) & 1u) != 0;
        fb[b].position = pos12[b];
        fb[b].load = load12[b];
    }
    robot::odom::Reading r;
    r.nfit = legodom::kNumJoints;
    r.fit_bus = bus;
    r.fb = fb;
    r.ok = ok;
    r.cal = &o->cal;
    r.quat = quat4;
    r.imu_valid = imu_valid != 0;
    r.imu_age_us = imu_age_us;
    o->t0_us += 20000;
    const legodom::Pose& p = o->feed.tick(r, o->t0_us);
    out4[0] = p.x;
    out4[1] = p.y;
    out4[2] = p.yaw;
    out4[3] = o->feed.odom().share();
    return o->feed.held();
}

// The link's frame (main/leg_odom.cpp linkFrame) built `after_us` after the last tick's start, on a board
// with this boot_id whose clock reads utc_us at the pose's own reading. Returns its length.
uint32_t sil_odom_frame(void* h, uint32_t boot_id, int32_t after_us, uint64_t utc_us, uint8_t* out32) {
    const Odom* o = static_cast<Odom*>(h);
    return static_cast<uint32_t>(linkproto::encodeLegPose(
        out32, robot::odom::linkPose(o->feed.sample(), boot_id, o->t0_us + after_us, utc_us)));
}

}  // extern "C"
