// What stands between the control loop and the walking reference (walkref.h) for a policy trained around
// it (#454; docs/firmware-design.md section 5.10). Such a run does not command joint angles: its action is
// a small correction, target = clip(reference(t) + residual * action). sim/walker_env.py (_walk_ref_tick,
// _action_to_ctrl) is the authority. The gait's arithmetic is walkref.cpp's; this holds the rules around
// it, which main/ctrl_task.cpp and host/sil_lib.cpp share so that they cannot drift apart:
//
//   start hold   the policy is given the stand command until the robot has stood kStartHoldS after the
//                takeover ramp: the tilt baseline (1 s) and the stand calibration (0.3 s + 0.2 s) need a
//                stand before the first step.
//   shoulders    fed only once the ramp is over (it moves the arms, and an arm that moves reads as a wall),
//                then from each reply; a missed reply keeps the last angle for kShoulderStaleTicks, after
//                which the wall reaction is off until both answer again.
//   legs         the stand calibration compares each pitch servo's goal in force (what the last tick wrote)
//                with its reading: off during the ramp, before the first write, and on a tick with a
//                missing leg reply.
//   range        no sensor is fitted: always kRangeMax, with which the controller is analytic7.
//
// The gait clock: the trained env observes the phase, uses it for the reference and advances it at the END
// of the tick. A caller that advances first gives both the phase from BEFORE its advance.
//
// Pure: no hardware, no clock, no globals.
#pragma once
#include "walkref/walkref.h"

namespace walkref {

inline constexpr float kStartHoldS = 1.2f;         // record 2026-12-24 section 10.4
inline constexpr int kShoulderStaleTicks = 10;     // 0.2 s
inline constexpr double kPlayerDt = 0.02;          // the nominal period (walkref.h Input::dt)

// What this tick measured, in the policy's joint order (LEG_JOINTS).
struct Sensed {
    float up[3] = {0.0f, 0.0f, 1.0f};      // the IMU's up vector with the heading removed
    float gyro[3] = {0.0f, 0.0f, 0.0f};
    float leg_pos[kNumLeg] = {};           // rad
    bool legs_ok = false;                  // every leg servo answered this tick
    float shoulder[2] = {0.0f, 0.0f};      // rad, L and R
    bool shoulder_ok[2] = {false, false};  // answered this tick
};

class Player {
  public:
    constexpr Player() { in_.have_shoulders = in_.have_legs = false; }

    // Back to a robot that has not stood yet: at an arm, and on every limp tick.
    void stop();
    void setStartHold(float seconds) { hold_s_ = seconds; }      // a replay of a recorded episode: 0

    // First, once per tick: settled = the takeover ramp is over. Zeroes the locomotion channels (vx, vy,
    // wz) of the command while the start hold lasts.
    void gate(bool settled, float cmd[3]);
    bool holding() const { return hold_ticks_ < holdTicks(); }

    // The reference for this tick, on the command and phase the policy observes this tick.
    void tick(const float cmd[3], float phase, float freq, const Sensed& in);
    // reference + residual, clipped to the stops. zero: the action's part left out (the bench's check of
    // the reference alone).
    void target(const float action[kNumLeg], float out[kNumLeg], bool zero = false) const;
    // The goals this tick wrote on the bus, rad.
    void wrote(const float goal[kNumLeg]);

    // The wall reaction steers: from its trigger until its command has faded out.
    bool reacting() const { return out_.h > 0.0f || (out_.flags & kFlagReacting) != 0; }
    // No step or sway is left of the last walk.
    bool standing() const { return (out_.flags & kFlagStanding) != 0; }
    const Output& output() const { return out_; }
    const State& state() const { return s_; }
    const Input& input() const { return in_; }       // the last tick's
    bool legsUsed() const { return in_.have_legs; }
    bool shouldersUsed() const { return in_.have_shoulders; }

  private:
    int holdTicks() const { return static_cast<int>(hold_s_ / static_cast<float>(kPlayerDt) + 0.5f); }

    State s_;
    Input in_;
    Output out_;
    float hold_s_ = kStartHoldS;
    int hold_ticks_ = 0;
    bool settled_ = false;
    bool wrote_ = false;
    float goal_[kNumLeg] = {};
    float shoulder_[2] = {0.0f, 0.0f};
    int stale_[2] = {kShoulderStaleTicks + 1, kShoulderStaleTicks + 1};   // ticks since the last reply
};

// The pose the reference stands in: its output at the first tick of a level stand. The trained stand is
// this plus the residual, not the plant's zero pose.
void standPose(float out[kNumLeg]);

}  // namespace walkref
