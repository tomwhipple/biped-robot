// A get-up policy trained around a recorded reference: the player that runs it and the guard that
// watches it (#454; docs/firmware-design.md section 5.9).
//
// Such a run (rise_ref_residual > 0) does not command joint angles: its action is a small
// correction on a recorded get-up, target(t) = clip(clip(reference(t)) + residual * action), and the
// policy sees how far along the reference is in command channel 5. sim/walker_env.py
// (_action_to_ctrl, _rise_ref, _phase_cmd) is the authority; Player is that code:
//
//   frame    k = k0 + ticks since the start, held at the last one. The table has one frame per
//            control tick (the generator refuses anything else), so there is no interpolation.
//   k0       0 lying on the back; the frame where the reference itself lies face down for a start
//            on the front (sim/mjx/eval_precision.py ref_prone_phase).
//   phase    k / frames, at most 1; 1 from the tick the robot counts as standing.
//   standing up_z > 0.9 for 25 ticks in a row. The env also wants the pelvis above 0.85 of the
//            standing height; the robot has no height sensor, so here the reference's own pelvis
//            must be above it (frame >= stand_from).
//
// THE HEADING. The policy's `up` is the torso's z axis in the WORLD frame, which turns with the
// heading. Every other policy is fed it with the heading removed (imu.h upYawStripped...), which is
// the trained vector while the torso is within 90 deg of upright pitch and flips sign past it: a
// get-up passes there. So a get-up measures its heading once, at the start, from where the torso's z
// axis points (level, when lying), and is fed the raw vector turned into the trained start's heading.
//
// THE GUARD. The normal fall guard (45 deg from upright, 200 ms) would stop every get-up at once, so
// until the robot stands it is replaced by three rules, and it is back on the tick the robot stands:
//
//   off the reference   the direction of gravity in the torso is more than kGuard.off_deg from the
//                       reference's at this frame, for kGuard.off_ms without a break
//   not up              kGuard.late_ms after the reference's last frame, still not standing
//   not following       kGuard.joints or more joints at once are off their goals, for
//                       kGuard.joints_ms without a break (track())
//
// The first compares gravity in the body frame, which has no heading in it. It cannot see a limp robot
// that lies as the reference does, which on the front is most of the get-up; the third can, because the
// reference moves the goals on and limp joints stay where they are. It wants several joints, so that
// one dead servo or one joint held by the floor does not end a get-up that may still stand.
// A joint is off its goal when it is more than kGuard.joint_deg from it. One that does not answer is
// judged on its last reading, and counts as off once it has been silent for kGuard.silent_ms: a
// dropped reply decides nothing, but servos that stay silent have lost their supply or their bus, and
// nothing then says that the robot follows. So lost feedback ends the get-up; it never hides a failure.
// Numbers and evidence: experiments/policy/getup-guard/. The caller limps and latches a fall, as for
// any other fall.
//
// Pure: no hardware, no clock, no globals; the reference is the caller's (getup/deployed.h).
#pragma once
#include <stdint.h>

namespace getup {

inline constexpr int kPhaseCmd = 5;           // the command channel that carries phase()

// A recorded get-up, as tools/gen_obs_spec.py writes it (obs/rise_ref.h).
struct Reference {
    int frames = 0;                   // one per control tick
    int joints = 0;
    float residual = 0.0f;            // rad per unit action
    const float* q = nullptr;         // [frames][joints] rad, within the stops
    const float* gravity = nullptr;   // [frames][3] world up in the torso frame
    const float* lo = nullptr;        // [joints] rad, the stops
    const float* hi = nullptr;
    int prone_start = 0;              // the frame a start on the front begins at
    int stand_from = 0;               // first frame whose pelvis is at a standing height
    float heading_supine = 0.0f;      // rad: where the torso z axis points in the trained starts
    float heading_prone = 0.0f;
};

struct GuardLimits {
    float off_deg;
    uint32_t off_ms;
    uint32_t late_ms;
    float joint_deg;
    int joints;
    uint32_t joints_ms;
    uint32_t silent_ms;
};
inline constexpr GuardLimits kGuard = {45.0f, 1000u, 2000u, 30.0f, 4, 1000u, 200u};
inline constexpr int kMaxJoints = 17;         // the bus; a reference with more is refused

inline constexpr float kStandUpZ = 0.9f;      // walker_env's `recovered` line (25.8 deg)
inline constexpr int kStandTicks = 25;        // walker_env _stand_hold_n
// A start is lying flat: the torso's forward axis (x, out of the chest) within 30 deg of straight up
// (on the back) or straight down (on the front).
inline constexpr float kLyingGx = 0.86603f;
enum class Start : uint8_t { kNone = 0, kSupine = 1, kProne = 2 };

enum class Event : uint8_t {
    kNone = 0,
    kStood = 1,       // counts as standing from this tick on: the normal guards apply
    kOffReference = 2,
    kNotUp = 3,
    kNotFollowing = 4,
};
// The event ends the get-up: the caller limps.
constexpr bool failed(Event e) {
    return e == Event::kOffReference || e == Event::kNotUp || e == Event::kNotFollowing;
}
const char* eventName(Event e);

// Which way up a robot with gravity direction g (world up in the torso frame) is lying.
Start startPose(const float g[3]);

class Player {
  public:
    // Start a get-up from the attitude `quat` (wxyz, torso -> world). kNone: not lying on its back
    // or front as a trained start does; nothing runs.
    Start begin(const Reference& ref, const float quat[4]);
    void stop() { *this = Player(); }
    bool running() const { return ref_ != nullptr; }
    bool stood() const { return stood_; }
    // The reference has reached its last frame.
    bool ended() const { return ref_ != nullptr && k_ >= ref_->frames - 1; }
    int frame() const { return k_; }
    float offDeg() const { return off_deg_; }     // the last valid sample's angle to the reference

    // Once per tick after the one that began it, on the attitude sensed this tick, before phase() and
    // target(). An invalid sample decides nothing and breaks a run, as in fallguard. kStood is
    // reported once; from then on this guard is silent.
    Event sense(bool valid, const float quat[4], uint32_t dt_ms);
    // Once per tick after sense(): the goals written on the tick before and the positions read on this
    // one (rad, the reference's joints), the last good reading where fresh[j] is false. kNotFollowing or
    // kNone; silent once standing.
    Event track(const float* goal, const float* q, const bool* fresh, uint32_t dt_ms);
    int jointsOff() const { return joints_off_; }             // of the last track()
    float phase() const;                                      // command channel 5
    void up(const float quat[4], float out[3]) const;         // the observation's up vector
    // The joint targets for this tick's action. `out` may alias `action`.
    void target(const float* action, float* out) const;
    void advance();                                           // the end of the tick

  private:
    const Reference* ref_ = nullptr;
    int k_ = 0;
    int up_ticks_ = 0;
    bool stood_ = false;
    float turn_c_ = 1.0f, turn_s_ = 0.0f;
    float off_deg_ = 0.0f;
    uint32_t off_ms_ = 0, late_ms_ = 0;
    int joints_off_ = 0;
    uint32_t joints_ms_ = 0;
    uint32_t silent_ms_[kMaxJoints] = {};
};

}  // namespace getup
