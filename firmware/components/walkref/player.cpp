#include "walkref/player.h"

#include <string.h>

namespace walkref {

void Player::stop() {
    const float hold = hold_s_;
    *this = Player();
    hold_s_ = hold;
}

void Player::gate(bool settled, float cmd[3]) {
    settled_ = settled;
    if (!holding()) return;
    cmd[0] = cmd[1] = cmd[2] = 0.0f;
    if (settled) ++hold_ticks_;
}

void Player::tick(const float cmd[3], float phase, float freq, const Sensed& in) {
    memcpy(in_.cmd, cmd, sizeof in_.cmd);
    in_.phase = phase;
    in_.freq = freq;
    memcpy(in_.up, in.up, sizeof in_.up);
    memcpy(in_.gyro, in.gyro, sizeof in_.gyro);
    in_.have_shoulders = settled_;
    for (int i = 0; i < 2; ++i) {
        if (in.shoulder_ok[i]) {
            shoulder_[i] = in.shoulder[i];
            stale_[i] = 0;
        } else if (stale_[i] <= kShoulderStaleTicks) {
            ++stale_[i];
        }
        in_.shoulder[i] = shoulder_[i];
        if (stale_[i] > kShoulderStaleTicks) in_.have_shoulders = false;
    }
    in_.range = kRangeMax;
    memcpy(in_.leg_pos, in.leg_pos, sizeof in_.leg_pos);
    memcpy(in_.leg_goal, goal_, sizeof in_.leg_goal);
    in_.have_legs = settled_ && wrote_ && in.legs_ok;
    in_.dt = kPlayerDt;
    walkref::tick(s_, in_, out_);
}

void Player::target(const float action[kNumLeg], float out[kNumLeg], bool zero) const {
    static constexpr float kNone[kNumLeg] = {};
    residual(out_.q, zero ? kNone : action, out);
}

void Player::wrote(const float goal[kNumLeg]) {
    memcpy(goal_, goal, sizeof goal_);
    wrote_ = true;
}

void standPose(float out[kNumLeg]) {
    State s;
    Output o;
    walkref::tick(s, Input(), o);
    memcpy(out, o.q, sizeof o.q);
}

}  // namespace walkref
