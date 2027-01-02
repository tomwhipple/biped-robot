// libctrl_sil -- the C boundary of the software-in-the-loop harness.
//
// See docs/sil-harness.md. The sim hands this library exactly what the bus and
// the IMU driver deliver on the robot; the library runs the REAL firmware
// control path (obs::, policy::, the actuation/Calibration maps) and hands
// back exactly what a SYNC WRITE would put on the wire. Nothing in here or
// below knows it is talking to a simulator.
//
// Plain C layout so python can ctypes it. Every array is fixed-width for a
// given build, and the widths ARE the compiled policy's (obs_spec.h: bus,
// cmd, act and obs widths 17/7/12/165 for the v6 legs' walk policies,
// 17/7/16/201 for a run that drives the arms, profile v6ar): one
// library per policy profile (firmware/host/Makefile POLICY). sil_spec()
// reports every width, and the python harness sizes its ctypes structs from
// the same obs_spec.h and refuses a library whose widths differ, so a layout
// change can never silently reinterpret the harness's bytes.
#ifndef BIMO_SIL_H
#define BIMO_SIL_H

#include <stdint.h>

#ifdef __cplusplus
#include "obs/bus_map.h"
#include "obs/obs_spec.h"
#define SIL_NUM_BUS obs::kNumBusJoints   // every servo on the bus (bus_map.h)
#define SIL_NUM_CMD obs::kNumCmd         // command channels
#define SIL_ACT_DIM obs::kActDim         // the policy's joints
#define SIL_OBS_DIM obs::kObsDim         // the stacked observation
#endif
#if !defined(SIL_NUM_BUS) || !defined(SIL_NUM_CMD) || \
    !defined(SIL_ACT_DIM) || !defined(SIL_OBS_DIM)
#error "a C reader of sil.h defines SIL_NUM_BUS, SIL_NUM_CMD, SIL_ACT_DIM and SIL_OBS_DIM to the widths sil_spec() reports"
#endif

#ifdef __cplusplus
extern "C" {
#endif

// ---------------------------------------------------------------------------
// ARRAY ORDER -- read this before writing a harness against the struct.
//
// pos_ticks, vel_ticks, goal_ticks and goal_speed cover EVERY servo on the
// robot's bus (obs/bus_map.h, 17 of them), in BUS INDEX order:
//
//     slot = obs::busIndexOfId(servo_id)  (bus index, NOT id - 1)
//     policy joint j  <->  slot obs::policyToBus(j)
//
// Slot 0 is R_hip_roll (servo 52), which is policy joint 7 -- a real
// permutation, and putting it on the C boundary is what makes it testable
// end to end. The slots of servos the policy does not drive (the neck and
// arms) are sensed but not observed, and their goals HOLD:
// the run's trained target for a servo it holds (obs_spec.h kHeld*), else
// the position sensed on the first tick after sil_reset -- ctrl_task's hold,
// without its takeover ramp.
// sil_spec() reports "sensor_index":"bus_index", the kServoId array and the
// bus map, so the python side asserts the convention rather than assume it.
// ---------------------------------------------------------------------------

typedef struct {                       // what the bus + IMU actually deliver
    uint16_t pos_ticks[SIL_NUM_BUS];   // present position, reg 56 semantics
                                       //   (sign in BIT15, sign-magnitude),
                                       //   bus order
    int16_t vel_ticks[SIL_NUM_BUS];    // present speed, reg 58 semantics: the
                                       //   BIT15 sign-magnitude word, carried
                                       //   in an int16_t
    float up[3];                       // IMU up-vector, body frame
    float gyro[3];                     // rad/s, body frame
    float cmd[SIL_NUM_CMD];            // command channels (harness-supplied)
} SilSensors;

typedef struct {
    uint16_t goal_ticks[SIL_NUM_BUS];  // SYNC WRITE view, bus order. With
                                       //   shaping on (the default, as
                                       //   deployed) the policy's slots are
                                       //   the C2-shaped targets, NOT the raw
                                       //   action map; see sil_set_shaper.
    float action[SIL_ACT_DIM];         // the raw [-1,1] policy action
                                       //   (diagnostics)
    float obs[SIL_OBS_DIM];            // the assembled obs (diagnostics/golden)
    uint16_t goal_speed[SIL_NUM_BUS];  // per-servo goal speed (reg 46,
                                       //   steps/s) the SYNC WRITE carries,
                                       //   bus order; 0 when shaping is off
} SilTargets;

// Load an exported policy and a calibration, then reset.
//   weights_path  the .silw f32 blob; its JSON sidecar is found beside it.
//                 NULL or "" -> the weights compiled into the firmware
//                 (policy/weights.h), so the harness runs before the
//                 exporter exists.
//   cal_path      JSON [{bus_id, zero_steps, dir}, ...]: one entry per servo
//                 the policy drives at least, any bus servo at most. NULL or
//                 "" -> the nominal Calibration() (zero_steps 2048, dir +1).
//   gait_freq_hz  gait-clock frequency; <= 0 -> the compiled obs::kGaitFreqHz.
// Returns 0 on success, negative on failure (see sil_last_error()).
int sil_init(const char* weights_path, const char* cal_path,
             float gait_freq_hz);

// History refill + clock zero: the mirror of what ctrl_task does when it
// (re)takes the bus. The next sil_tick refills the frame ring from its own
// first frame, exactly like walker_env's reset.
void sil_reset(void);

// One 20 ms control tick. Returns 0 on success, negative on failure.
int sil_tick(const SilSensors* in, SilTargets* out);

// A JSON description of the obs spec this library was built against: dims
// (every struct width above among them), frame offsets, the kServoId
// permutation, the policy profile, a hash of the layout for drift detection,
// and which policy weights are loaded. Valid before sil_init.
const char* sil_spec(void);

// Additive to the ABI in docs/sil-harness.md: the text of the last failure.
// Never NULL. Kept because "sil_init returned -2" is a bad debugging story
// when the sidecar path is the thing that is wrong.
const char* sil_last_error(void);

// sil_abi 3 (the 17-servo bus arrays above; 2 added this call): the C2
// command shaper's pole in Hz, the mirror of ctrl_task's
// g_shape_hz (CLI `shape`). sil_init resets it to the firmware default
// (obs::kShaperPoleHz -- boot state), so a harness that wants the legacy raw
// targets calls sil_set_shaper(0) after init. Changing the pole mid-run is
// continuous (shaper state carries over), exactly as on the robot; sil_reset
// reseeds the shaper from the next tick's sensed positions, the mirror of
// ctrl_task reseeding from measured q on a torque (re)engage.
void sil_set_shaper(float pole_hz);

// sil_abi 4: the motion limiter (obs::MotionLimiter), the mirror of
// ctrl_task's g_limit_* (CLI `limit`), in the CLI's deg units: vmax deg/s,
// amax deg/s^2, jmax deg/s^3 (0 = no jerk limit); vmax or amax 0 = off.
// sil_init resets it OFF (the boot state). It runs after the shaper; while
// on, every policy joint's goal speed is the limited velocity
// (obs::limitGoalSpeedSteps). A change is continuous; sil_reset (and off ->
// on) reseeds it from the next tick's sensed positions, at rest.
void sil_set_limiter(float vmax_deg_s, float amax_deg_s2, float jmax_deg_s3);

// The stance trim on the gait clock (#297 B2), ctrl_task's `trim policy on`: after the shaper, before
// the limiter, balance::TrimDriver on gaitplay::supportFromPhase(phase, clockWalking(cmd, obs::kStandBand)). Gains and
// the learned trims T (rad, hike convention); resets the trim now. sil_reset stops it and keeps T.
// 0 = ok. sil_trim_state: hike (rad), T_L, T_R, state (balance::TrimState).
int sil_set_trim(int on, float kp, float ki, float t_l, float t_r);
void sil_trim_state(float* out4);

// sil_abi 4, pure (no sil_init needed): a FRESH obs::MotionLimiter at the
// given limits, seeded at q0 (kNumJoints rad) at rest, stepped through n
// ticks of targets (n x kNumJoints rad, row-major), writing each tick's
// limited position (rad) and velocity (rad/s) to out_pos / out_vel (n x
// kNumJoints). Returns the boxcar length (taps), or < 0 on bad arguments.
// For pinning the training env's copy of the law to the compiled one
// (tests/test_fw_limit.py).
int sil_limit_trace(float vmax_deg_s, float amax_deg_s2, float jmax_deg_s3,
                    int n, const float* q0, const float* targets,
                    float* out_pos, float* out_vel);

// The stand-clock option, the mirror of ctrl_task's g_stand_clock (CLI
// `standclock`): 0 run (as trained, the boot state sil_init restores),
// 1 freeze, 2 coast to stand_phase (rad). See obs::StandClock.
void sil_set_stand_clock(int mode, float stand_phase);

// A get-up around a recorded reference (components/getup; sil_spec "getup" says whether this build
// has one). ctrl_task's whole get-up runs in sil_tick: the start from the attitude, the reference and
// the phase (SilSensors.cmd and .up are not used), the get-up guard, and once up the fall and flail
// guards. The attitude (wxyz, torso -> world) is set before every tick; a tick without one is an
// error. After a refusal or a trip every goal is the present position and the caller cuts torque, as
// the robot does. sil_reset starts afresh.
//   sil_set_getup    0: the plain action map, for checks of the layers under it. On at load; sil_init
//                    keeps it.
//   sil_set_getup_residual  rad per unit action, for the weights of another run around the SAME
//                    recording (sil_init loads any run's .silw; its residual is the other number that
//                    is the run's own). sil_init restores the compiled one, which is all the robot
//                    has. sil_spec reports the one in use. 0 = ok; resets.
//   sil_set_ramp     1: ctrl_task's 1 s takeover ramp from the measured pose (off at sil_init)
//   sil_getup_state  out4: SilGetup, the angle to the reference (deg), the frame, the flail trip
enum SilGetup {
    SIL_GETUP_IDLE = 0,
    SIL_GETUP_RUNNING = 1,
    SIL_GETUP_STOOD = 2,
    SIL_GETUP_REFUSED = 3,         // not lying on its back or front
    SIL_GETUP_OFF_REFERENCE = 4,
    SIL_GETUP_NOT_UP = 5,
    SIL_GETUP_FELL = 6,            // after standing: the fall guard
    SIL_GETUP_FLAIL = 7,           // after the reference's end: the flail guard
    SIL_GETUP_NOT_FOLLOWING = 8,   // joints off their goals
    SIL_GETUP_IMU_LOST = 9         // the IMU silent for longer than imu::kLostMs (sil_set_imu_age)
};
// Time since the IMU last answered, ms, for the ticks that follow (0 after sil_reset). The caller then
// keeps giving the last attitude, up and gyro, as the robot's sampler does.
void sil_set_imu_age(uint32_t ms);
// The same for an IMU that answers with the same numbers since `ms` ago: the age follows from the driver's
// check (imu::FrozenCheck).
void sil_set_imu_frozen(uint32_t ms);
int sil_set_attitude(const float* quat);
void sil_set_getup(int on);
int sil_set_getup_residual(float rad);
void sil_set_ramp(int on);
void sil_getup_state(float* out4);

// A walk around the walking reference (components/walkref; sil_spec "walkref" says whether this build has
// one). sil_tick then runs ctrl_task's whole walk: the start hold, the reference on the phase from before
// the tick's advance, the residual, and the fall and flail guards with the walk recovery. The shoulders'
// pos_ticks are read (the wall reaction), and .up must be the robot's: heading removed. sil_init boots the
// shaper and the stand clock as the run was trained.
//   sil_set_walkref     0: the plain action map, for checks of the layers under it. On at load; sil_init
//                       keeps it. Resets.
//   sil_set_start_hold  s of stand before a walking command gets through (sil_init: 1.2, as the robot)
//   sil_set_heading     1: ctrl_task's heading hold (off at sil_init; on at the robot's boot). Needs
//                       sil_set_attitude before every tick.
//   sil_walkref_state   out20: SilWalkref, the flail trip, the walk recoveries, walkref flags, the wall
//                       reaction's level, rock_hat (rad), 1 in the start hold, the flail guard's peak pose
//                       (deg), then the 12 reference angles (rad)
enum SilWalkref {
    SIL_WALKREF_RUNNING = 0,
    SIL_WALKREF_FELL = 1,          // the fall guard: limp, the caller cuts torque
    SIL_WALKREF_FLAIL = 2,         // the flail guard: every goal frozen where the servo was, torque on
    SIL_WALKREF_IMU_LOST = 3       // the IMU silent (sil_set_imu_age): as a fall
};
void sil_set_walkref(int on);
void sil_set_start_hold(float seconds);
void sil_set_heading(int on);
void sil_walkref_state(float* out20);

#ifdef __cplusplus
}  // extern "C"
#endif

#endif  // BIMO_SIL_H
