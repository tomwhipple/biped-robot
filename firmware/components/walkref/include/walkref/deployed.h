// Whether this build's policy was trained around the walking reference: kFitted. Generated into the policy
// set (build/policy/<set>/obs/walk_ref.h) only for a run that was (obs_spec.h OBS_WALK_REF); every other
// build compiles kFitted = false and links nothing of this component.
//
// params.h carries the residual map and the stand band the component was generated with. The run's own are
// in walk_ref.h, read from its env: a run trained with others does not compile.
//
// kBoot*: what the CLI's `shape` and `standclock` start at. Such a run boots as it was trained; every other
// build boots at the firmware's own defaults, as before.
#pragma once
#include "obs/actuation.h"
#include "obs/assembler.h"
#include "obs/bus_map.h"
#include "obs/obs_spec.h"
#include "walkref/player.h"

#ifdef OBS_WALK_REF
#include "obs/walk_ref.h"
#endif

namespace walkref {

#ifdef OBS_WALK_REF
inline constexpr bool kFitted = true;
inline constexpr float kBootShaperHz = obs::kWalkShaperHz;                    // fw_shaper_hz
inline constexpr obs::StandClock kBootStandClock = obs::StandClock::kCoast;   // clock_stand_coast, to
inline constexpr float kBootStandPhase = obs::kWalkCoastPhase;                // this phase, rad

namespace detail {
constexpr bool near(float a, float b) { return a - b < 1e-6f && b - a < 1e-6f; }
constexpr bool sameText(const char* a, const char* b) {
    while (*a && *a == *b) ++a, ++b;
    return *a == *b;
}
constexpr bool sameResidualMap() {
    for (int j = 0; j < kNumLeg; ++j) {
        if (!near(obs::kWalkResidual[j], gen::kResScale[j]) || !near(obs::kJointLo[j], gen::kLo[j]) ||
            !near(obs::kJointHi[j], gen::kHi[j])) {
            return false;
        }
    }
    return true;
}
constexpr bool sameJoints() {
    constexpr const char* kLeg[6] = {"hip_yaw", "hip_roll", "hip_pitch", "knee", "ankle", "ankle_roll"};
    for (int j = 0; j < kNumLeg; ++j) {
        const char* n = obs::kJointNames[j];
        if (n[0] != (j < 6 ? 'L' : 'R') || n[1] != '_' || !sameText(n + 2, kLeg[j % 6])) return false;
    }
    return true;
}
}  // namespace detail
static_assert(obs::kNumJoints == kNumLeg, "walkref: a policy of the twelve leg joints");
static_assert(detail::sameJoints(), "walkref: the policy's joints, L then R");
static_assert(detail::sameResidualMap(), "walkref: the run's residual map is not walkref/params.h's");
static_assert(detail::near(obs::kStandBand, gen::kStandBand), "walkref: the run's stand band");
static_assert(!obs::kClockStandFreeze && !obs::kSpeedClock, "walkref: the clock coasts at one rate");
#else
inline constexpr bool kFitted = false;
inline constexpr float kBootShaperHz = obs::kShaperPoleHz;
inline constexpr obs::StandClock kBootStandClock = obs::StandClock::kRun;
// pi/2, measured on the robot 2026-11-02 (experiments/policy/stand-still): used only once `standclock
// coast` is given.
inline constexpr float kBootStandPhase = 1.57079633f;
#endif

// The wall reaction's sensors: the shoulders' places on the bus.
constexpr int busIndexOfName(const char* name) {
    for (int b = 0; b < obs::kNumBusJoints; ++b) {
        const char* a = obs::kBusJointNames[b];
        const char* n = name;
        while (*a && *a == *n) ++a, ++n;
        if (*a == *n) return b;
    }
    return -1;
}
inline constexpr int kShoulderBus[2] = {busIndexOfName("L_shoulder"), busIndexOfName("R_shoulder")};
static_assert(kShoulderBus[0] >= 0 && kShoulderBus[1] >= 0, "walkref: the bus has no shoulders");

}  // namespace walkref
