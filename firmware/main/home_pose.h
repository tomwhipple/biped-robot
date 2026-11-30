// The HOME pose: one plant-frame angle per bus joint. `home` (cli.cpp
// homeAll, and so the wireless reset and every autohome) drives each fitted
// servo here, and `cal zero` latches the pose the robot is held in as this.
//
// Every calibration row is in the PLANT's frame: zero_steps is the tick at
// plant angle 0 (obs/actuation.h), so a policy's targets, the envelope
// (mech_envelope.h) and the telemetry all mean the same angle. For the legs
// and the neck the home pose IS plant 0 (the stand), so their rows are 0 and
// home is their calibrated zero, as it always was. The arms' home is folded
// (Tom 2026-11-29, #368: "`home` keeps the arms folded"), which is not the
// plant's 0 (the arm hanging straight, the forearm in line), so their rows
// carry the fold's plant angle.
//
// Paired with docs/servo-map.md 3.2 (the arms' `cal set` rows are computed
// from these angles: zero = home tick - dir x angle x 4096/360) the way
// mech_envelope.h pairs with 3.3: change one, change both, one commit.
// tools/bus_cal.py reads this table (HOME_DEG) so the bench tools hold an
// unnamed joint at home too.
//
// Header-only and ESP-IDF-free, so the host gate compiles it (test_obs.cpp).
#pragma once

#include <stdint.h>

#include "mech_envelope.h"
#include "obs/actuation.h"
#include "obs/bus_map.h"

namespace robot {

// Degrees, plant joint frame, bus order (obs/bus_map.h).
//  legs, neck  0: the stand
//  elbow       -100: the FOLD HARD STOP, measured on the bench 2026-11-16:
//              1138 ticks (100 deg) open from it the forearm comes in line
//              with the upper arm, the plant's 0 (docs/servo-map.md 3.2,
//              arms). The plant's own elbow range ends there too (ARM_ROM
//              in cad/v6/dimensions_v6.py: -100 .. +10).
//  shoulder    -15: an ESTIMATE, to be confirmed on the robot (#368). Nobody
//              has measured where the owner's home pose ("elbows backward,
//              forearms pulled up") puts the upper arm in the plant's frame.
//              -15 (15 deg forward of hanging) is the arms' folded rest pose
//              in the CAD and the plant (ARM_REST_SHOULDER, Tom 2026-10-06;
//              sim/mjx/robot_plant.py HOLD_DEG; profile v6ar's
//              kJointDefault), the folded pose the CAD sweeps clear of the
//              legs. The alternative reading, the arm hanging (0, how
//              docs/assembly.md 11d seats the upper arm on its horn), is one
//              horn tooth (14.4 deg) away. To correct it: measure the
//              shoulder's tick with the arm hanging plumb (plant 0), then
//              change this one entry per side and the matching `cal set` row
//              in docs/servo-map.md 3.2.
inline constexpr float kHomeDeg[obs::kNumBusJoints] = {
    0.0f,     //  1 R_hip_roll
    0.0f,     //  2 R_hip_pitch
    0.0f,     //  3 R_knee
    0.0f,     //  4 R_ankle
    0.0f,     //  5 L_hip_roll
    0.0f,     //  6 L_hip_pitch
    0.0f,     //  7 L_knee
    0.0f,     //  8 L_ankle
    0.0f,     //  9 R_hip_yaw
    0.0f,     // 10 L_hip_yaw
    0.0f,     // 11 R_ankle_roll
    0.0f,     // 12 L_ankle_roll
    0.0f,     // 13 neck_yaw
    -15.0f,   // 14 R_shoulder  ESTIMATE: confirm on the robot (above)
    -100.0f,  // 15 R_elbow     the fold hard stop, measured
    -15.0f,   // 16 L_shoulder  ESTIMATE: confirm on the robot (above)
    -100.0f,  // 17 L_elbow     the fold hard stop, measured
};

inline constexpr float homeRad(int b) { return kHomeDeg[b] * kDeg; }

// The home pose's goal ticks for bus joint b under `cal` (encoder-clamped,
// like every bus target; the caller clamps to the envelope as well).
inline int32_t homeSteps(int b, const obs::Calibration& cal) {
    return obs::busAngleToStepsRaw(b, homeRad(b), cal);
}

// Ticks from plant 0 to the home angle under direction `dir`, rounded as
// busAngleToStepsRaw rounds (|offset| < 2048, so nothing clamps).
inline int32_t homeOffsetSteps(int b, int dir) {
    obs::Calibration c;                     // zero 2048
    c.dir[b] = static_cast<int8_t>(dir);
    return obs::busAngleToStepsRaw(b, homeRad(b), c) - c.zero_steps[b];
}

// The zero_steps under which `pos`, read with joint b held at its home pose,
// is the home angle: what `cal zero` latches. May fall outside 0..4095, when
// plant 0 is off the encoder (the caller refuses that).
inline int32_t zeroFromHomeTicks(int b, int32_t pos, int dir) {
    return pos - homeOffsetSteps(b, dir);
}

namespace detail {
constexpr bool isArmJointName(const char* name) {
    return obs::detail::sameName(name, "L_shoulder") ||
           obs::detail::sameName(name, "L_elbow") ||
           obs::detail::sameName(name, "R_shoulder") ||
           obs::detail::sameName(name, "R_elbow");
}
constexpr bool homeIsZeroOffTheArms() {
    for (int b = 0; b < obs::kNumBusJoints; ++b) {
        if (!isArmJointName(obs::kBusJointNames[b]) && kHomeDeg[b] != 0.0f) {
            return false;
        }
    }
    return true;
}
constexpr bool homeIsInsideTheEnvelope() {
    for (int b = 0; b < obs::kNumBusJoints; ++b) {
        if (homeRad(b) < kMechLo[b] || homeRad(b) > kMechHi[b]) return false;
        if (kHomeDeg[b] <= -180.0f || kHomeDeg[b] >= 180.0f) return false;
    }
    return true;
}
}  // namespace detail
static_assert(detail::homeIsZeroOffTheArms(),
              "home pose: the legs and the neck stand at plant 0");
static_assert(detail::homeIsInsideTheEnvelope(),
              "home pose outside the mech envelope (or past +-180 deg)");

}  // namespace robot
