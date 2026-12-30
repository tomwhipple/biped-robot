// Two checks that a calibration fits the body (#454). The CLI refuses a `cal`
// form that would make a joint fail the seam check (`zero`, `set`, `dir`,
// `load`), reports a stored calibration that fails it (boot, `cal migrate`,
// `cal show`, `stat`), and refuses `home` and `run` while either check fails.
//
// Turning a servo half round without re-centring its horn moves every reading
// by 2048 ticks. The stored zero then either sits beside the encoder's 0/4095
// seam (2153 -> 105) or, if it was not re-latched, half a turn from the joint:
// `home` would swing the leg about 180 deg.
//
// Legs and neck only. The shoulders have no software limit and the elbows'
// travel is nearly the whole encoder (mech_envelope.h), so neither check can
// tell a wrong arm row from a right one.
//
// Header-only and ESP-IDF-free, so the host gate compiles it (test_obs.cpp).
#pragma once

#include <math.h>
#include <stdint.h>

#include "cal_store.h"
#include "home_pose.h"
#include "mech_envelope.h"

namespace robot {

inline constexpr float kTicksPerRad = 4096.0f / 6.283185307179586f;

// Where the joint's envelope falls on the encoder under this zero, NOT clamped
// to 0..4095 (lo <= hi). True if all of it is on the encoder, or joint b is an
// arm.
inline bool envelopeOnEncoder(int b, int32_t zero, int dir, int32_t& lo, int32_t& hi) {
    const int32_t a = zero + dir * static_cast<int32_t>(lrintf(kMechLo[b] * kTicksPerRad));
    const int32_t c = zero + dir * static_cast<int32_t>(lrintf(kMechHi[b] * kTicksPerRad));
    lo = a < c ? a : c;
    hi = a < c ? c : a;
    return isArmBusJoint(b) || (lo >= 0 && hi <= 4095);
}

// The farthest from home a joint can plausibly be: the longer side of its
// envelope plus 45 deg, at most 150 deg. A limp joint can lie outside the
// envelope; every leg travel measured on the robot (mech_envelope.h: yaw 87,
// roll 58, pitch 125, knee 130, ankle 78 deg) is inside this. A leg near the
// stand with its encoder half a turn off reads about 180 deg, outside it.
inline constexpr float kHomeMoveMarginDeg = 45.0f;
inline constexpr float kHomeMoveMaxDeg = 150.0f;

inline int32_t homeMoveLimitTicks(int b) {
    const float below = homeRad(b) - kMechLo[b], above = kMechHi[b] - homeRad(b);
    const float reach = (below > above ? below : above) + kHomeMoveMarginDeg * kDeg;
    const float cap = kHomeMoveMaxDeg * kDeg;
    return static_cast<int32_t>(lrintf((reach < cap ? reach : cap) * kTicksPerRad));
}

// May `home` drive joint b from `present` to `target` (ticks)?
inline bool homeMovePlausible(int b, int32_t present, int32_t target) {
    const int32_t d = present > target ? present - target : target - present;
    return isArmBusJoint(b) || d <= homeMoveLimitTicks(b);
}

// Does joint b's row fail the seam check? Fitted joints only: nothing drives
// an unfitted one.
inline bool calAcrossSeam(int b, const obs::Calibration& cal) {
    int32_t lo = 0, hi = 0;
    return cal.fitted[b] != 0 && !envelopeOnEncoder(b, cal.zero_steps[b], cal.dir[b], lo, hi);
}

// How many joints fail it.
inline int calSeamFaults(const obs::Calibration& cal) {
    int n = 0;
    for (int b = 0; b < obs::kNumBusJoints; ++b) n += calAcrossSeam(b, cal) ? 1 : 0;
    return n;
}

// Can joint b, reading `present`, be where this calibration says it is? `home`
// and `run` ask it of every fitted joint before torque goes on.
inline bool calReadingFits(int b, const obs::Calibration& cal, int32_t present) {
    return cal.fitted[b] == 0 || homeMovePlausible(b, present, homeSteps(b, cal));
}

}  // namespace robot
