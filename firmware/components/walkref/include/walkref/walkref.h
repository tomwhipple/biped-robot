// The analytic walking reference, controller `analytic9` (#417): the C++ port of
// sim/walk_ref_analytic.py's wref_step3 at the recorded parameters of sim/walk_ref_v6ar_v9.npz, with the
// IMU feedback on (walk_ref_feedback), and the residual map the deploy candidate
// robot_v9_walk_r7_labc_s128r24d1 was trained with (walk_ref_residual 0.15, walk_ref_residual_pitch 0.05).
// v9 = v7 + a forward range reading as a second trigger of the wall reaction (Input::range). With the
// range at kRangeMax (no return, no sensor: the default) the component is `analytic7` bit for bit.
// docs/design-v6/2026-12-24-walk-ref-firmware.md is the record (section 12: v9); the gait itself is
// docs/design-v6/2026-12-22-walk-ref-analytic.md (sections 28-30: the range sensor and v8 / v9).
//
// What one tick does (every 20 ms, before the policy's action is applied, as both training envs call it):
//   command    the operator's (vx, vy, wz), first-order filtered (t_cmd); "moving" = any |axis| > the band
//   engagement sway in first, then the step; out in the reverse order (the four ramps)
//   feedback   the tilt (pitch, roll from the up vector) less a baseline that adapts at the stand and freezes
//              while stepping, plus Tc x the gyro: the stance ankles' pitch and roll and the torso pitch
//   wall       either shoulder encoder off its slow baseline by ad_thr while walking forward (4 s after the
//              start): back off 1 s, turn in place 1.5 s away from the pushed side, blended in over 0.08 s.
//              v9: or the forward range reading below rg_x (0.25 m) while walking forward and no reaction
//              runs: back off 0.3 s, turn in place 1.5 s the command's turn way (left when straight). An
//              arm touch overrides a running range reaction (and wins the side on a shared tick)
//   gait       LIPM sway, sagittal sweep, min-jerk swing with lift, saturation (vx 0.15 / -0.10, vy 0.10,
//              wz 0.50), leg IK -> the 12 leg targets
//   stand cal  standing still >= 0.3 s: the legs' antisymmetric pitch-chain error integrates into rock_hat,
//              which re-zeroes the per-leg tilt (always applied, frozen while walking)
// Then the policy's 12 actions go through residual(): target = clip(q_ref + scale * clip(a, -1, 1), lo, hi).
//
// The control loop runs it through player.h, in a build whose policy was trained around it only
// (deployed.h); it has no global state. Pure: no hardware, no heap, no clock, libm only. Float32 for the gait math; the four timers and
// ramps of the state machine are double (State below says why).
//
// Joint order everywhere: LEG_JOINTS = L hip_yaw, hip_roll, hip_pitch, knee, ankle, ankle_roll, then the
// same for R (== the policy's order, gen_walkref_params.py checks it against the env). Angles are the
// firmware frame the policy observes (obs::busStepsToAngle with the calibration: the plant's joint angle
// less the zero offset), radians.
#pragma once
#include <stdint.h>

#include "walkref/params.h"

namespace walkref {

inline constexpr int kNumLeg = 12;

// The range input's "no return" value, m: what to pass with no sensor fitted, on a timeout, on an invalid
// status and when nothing is within range (the simulated sensor reads exactly this then). Any value >= the
// trigger distance (gen::kRgX, 0.25 m) gives the same output; kRangeMax is the one the training used.
inline constexpr float kRangeMax = gen::kRangeMax;

struct Input {
    float cmd[3] = {0.0f, 0.0f, 0.0f};   // vx m/s, vy m/s, wz rad/s: the command the policy observes (after
                                         //   the link clamp and the slew), unsaturated
    float phase = 0.0f;                  // rad, the gait clock (obs::GaitClock::phase()) BEFORE this tick's
                                         //   advance; the left foot swings while sin(phase) > 0
    float freq = 0.75f;                  // Hz, the gait clock's frequency
    float up[3] = {0.0f, 0.0f, 1.0f};    // the IMU up vector, body frame (x forward, y left), as observed
    float gyro[3] = {0.0f, 0.0f, 0.0f};  // rad/s body rates (x roll, y pitch, z yaw), as observed
    float shoulder[2] = {0.0f, 0.0f};    // rad, L and R shoulder encoder angles (bus joints 16, 14)
    bool have_shoulders = true;          // false: no wall reaction of either source (the Python's arm=None:
                                         //   its state holds; the range trigger runs inside it too)
    float range = kRangeMax;             // m, v9: the forward range sensor's latest reading, along its ray
                                         //   (one ray, 50 Hz; trained one tick old: the reading taken at the
                                         //   previous tick). kRangeMax on no return / timeout / invalid / no
                                         //   sensor. Never 0 or negative for "invalid": that reads as a wall.
                                         //   A NaN compares false and is also inert, but pass kRangeMax.
    float leg_pos[kNumLeg] = {};         // rad, the leg encoders (present position), LEG_JOINTS order
    float leg_goal[kNumLeg] = {};        // rad, the goal in force on each leg servo (what the last tick wrote)
    bool have_legs = true;               // false: the stand calibration holds rock_hat (legerr=None)
    double dt = 0.02;                    // s, the control period. Pass the NOMINAL period: the Python's
                                         //   timers land on exact multiples of the 20 ms tick, and the
                                         //   branch at each end is the float64 one only with dt == 0.02
};

// The Python state (walk_ref_analytic.wref_n(K) = 30 floats for v9; 29 for v6-v8) less the 10 floats that
// are identically unused at the recorded parameters (tools/gen_walkref_params.py OFF_TERMS refuses a
// reference that would use them): the feedback's foot offsets [7..10] (fb_kx, fb_ky, cs_kx, cs_ky 0: they
// stay 0), the elbow baselines [19, 20] (ad_el 0), v5's onset timers and stance trims [23..26] (on_*,
// st_k 0). Index = the Python state's.
struct State {
    double eng[2] = {0.0, 0.0};          // [0, 1]  engagement (sway, step), 0..1                 (double)
    float cmdf[3] = {0.0f, 0.0f, 0.0f};  // [2..4]  the filtered command
    float base[2] = {0.0f, 0.0f};        // [5, 6]  the tilt baseline (pitch, roll), rad
    float cap[2] = {0.0f, 0.0f};         // [11,12] the capture tilt (pitch, roll), rad
    bool fb_seeded = false;              // [13]    the baseline seeded (first tick takes the tilt)
    float h = 0.0f;                      // [14]    the wall reaction's level, 0..1
    double tmr = 0.0;                    // [15]    the reaction's timer, s (2.5 at a trigger, counts down) (double)
    float side = 0.0f;                   // [16]    the turn's sign (+1 left: the right shoulder was pushed)
    float sh_base[2] = {0.0f, 0.0f};     // [17,18] the shoulders' baselines, rad
    double t_on = 0.0;                   // [21]    time since the start, capped at ad_arm, s     (double)
    bool rx_seeded = false;              // [22]    the shoulder baselines seeded
    bool rg_kind = false;                // [29]    v9: the latest reaction's source is the range (false: an
                                         //         arm touch, or none yet); kept after the reaction ends
    float rock_hat = 0.0f;               // [27]    v6's per-leg tilt estimate, rad
    double t_stand = 0.0;                // [28]    time standing still, s                         (double)
};
// Why four doubles: eng, tmr, t_on and t_stand step by dt / T or dt each tick and are compared with their
// clips (>= 1, <= 0, > 0). The ramps and the 2.5 s timer are exact multiples of the 20 ms tick, so the
// comparison at the end is a tie the Python breaks by float64 rounding; float32 breaks some the other way
// (the reaction's timer ends at tick 126 instead of 125, and h then ramps out one tick late: 0.04 off for
// 0.5 s). Doubles with dt = 0.02 reproduce every such branch; the cost is a few soft-float operations.

// Output flags (Output::flags)
enum : uint16_t {
    kFlagMoving = 1u << 0,         // the command is outside the stand band
    kFlagStepping = 1u << 1,       // step engagement > 0 (the tilt baseline frozen)
    kFlagWalking = 1u << 2,        // step engagement > 0.5 (the wall detector may fire)
    kFlagTrigger = 1u << 3,        // the wall reaction triggered on this tick (either source)
    kFlagReacting = 1u << 4,       // the reaction's timer is running (h ramps toward 1)
    kFlagStanding = 1u << 5,       // standing still (no command, both engagements 0)
    kFlagCalActive = 1u << 6,      // ... for >= cal_t0 with the leg errors present: rock_hat integrated
    kFlagSwingL = 1u << 7,         // the left foot is in swing (no ankle feedback on it)
    kFlagSwingR = 1u << 8,         // the right foot is in swing (== Output::swing_r)
    kFlagRangeTrigger = 1u << 9,   // v9: this tick's trigger is the range's (kFlagTrigger is set too)
    kFlagRangeReact = 1u << 10,    // v9: the latest reaction's source is the range (State::rg_kind)
    kFlagBackOff = 1u << 11,       // the reaction is in its back-off (timer above its turn's length)
};

struct Output {
    float q[kNumLeg] = {};     // the 12 leg targets (the reference), rad, LEG_JOINTS order
    uint16_t flags = 0;        // kFlag*
    float h = 0.0f;            // the reaction's level after this tick (also State::h)
    float rock_hat = 0.0f;     // v6's estimate after this tick
    bool swing_r = false;      // the right foot is in swing (also kFlagSwingR)
};

// The state of a stand: engagement 0, the command filter at 0, the feedback and the detector unseeded.
// What both envs do at an episode reset; on the robot, at each (re)arm before the first tick.
void reset(State& s);

// One control tick. q is the reference the residual is added to.
void tick(State& s, const Input& in, Output& out);

// The residual map: target[j] = clip(q_ref[j] + kResScale[j] * clip(action[j], -1, 1), kLo[j], kHi[j]) --
// walker_env._action_to_ctrl under walk_ref_residual (walk_ref_residual_pitch on, no reaction-gated
// scale). action: the policy's 12 outputs, LEG_JOINTS order. A NaN action is the clip's business (it
// passes through std::fmin/fmax as the other operand), so callers must not feed one.
void residual(const float q_ref[kNumLeg], const float action[kNumLeg], float target[kNumLeg]);

// The stand calibration's measured rock from the pitch-chain servo errors e = goal - reading
// (walk_ref_analytic.cal_step6): (tilt(e_L) - tilt(e_R)) / 2 with tilt(e) = -(e_ankle - e_knee + e_hip).
// Exposed for the bench (the owner's checklist reads it while the robot stands).
float measuredRock(const float leg_pos[kNumLeg], const float leg_goal[kNumLeg]);

}  // namespace walkref
