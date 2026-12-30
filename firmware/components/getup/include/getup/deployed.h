// The reference this build's policy was trained around, or none: kFitted says which. The table is
// generated into the policy set (build/policy/<set>/obs/rise_ref.h) only for a run that has one
// (obs_spec.h OBS_RISE_REF); every other build compiles kFitted = false and no table.
#pragma once
#include "getup/getup.h"
#include "obs/obs_spec.h"

#ifdef OBS_RISE_REF
#include "obs/rise_ref.h"
#endif

namespace getup {

#ifdef OBS_RISE_REF
inline constexpr bool kFitted = true;
inline constexpr Reference kReference = {
    obs::kRiseFrames,     obs::kNumJoints, obs::kRiseResidual,   &obs::kRiseQ[0][0],
    &obs::kRiseGravity[0][0], obs::kJointLo, obs::kJointHi,      obs::kRiseProneStart,
    obs::kRiseStandFrom,  obs::kRiseHeadingSupine,               obs::kRiseHeadingProne};
// The pose the policy holds once up: the reference's last frame. The flail guard's stand.
inline constexpr const float* kStand = obs::kRiseQ[obs::kRiseFrames - 1];
static_assert(obs::kNumCmd > kPhaseCmd, "getup: the phase is command channel 5");
static_assert(obs::kRiseStandHold == kStandTicks, "getup: the env's standing hold");
#else
inline constexpr bool kFitted = false;
inline constexpr Reference kReference = {};
inline constexpr const float* kStand = obs::kJointDefault;
#endif

}  // namespace getup
