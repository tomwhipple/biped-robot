// IMU interface + mounting-offset maths.
//
// The part is the QMI8658C ON the General Driver board (I2C 0x6B on GPIO
// 32/33 -- board.h), not the external GY-BNO085 breakout the earlier design
// assumed. That swap matters more than a part number: the BNO085 was a
// sensor HUB that fused on-chip and handed us a quaternion, and the QMI8658C
// is raw, so the fusion runs here. See fusion.h.
//
//   StubImu     always level, zero rates -- lets the whole control loop, the
//               obs assembler and the CLI be exercised with no part fitted
//   Qmi8658Imu  I2C + host-side fusion (qmi8658.h; ESP-only, needs a bus)
//
// The BNO085 remains the documented upgrade path onto header P1 -- 0x4A/0x4B
// are reserved for it (docs/sensor-expansion.md) -- so this interface stays
// the seam and neither driver is privileged.
//
// The mounting rotation is applied here rather than in the obs assembler
// because it is a property of how the board is screwed to the torso, and the
// Open Duck runtime does the same at deploy. It is pure maths, so it is
// host-tested.
#pragma once
#include <stdint.h>

namespace imu {

struct Sample {
    // The torso's OWN z-axis expressed in the WORLD frame -- the third COLUMN
    // of the body->world rotation. Upright is (0,0,1).
    //
    // Read that twice: it is NOT gravity in the body frame. The two are
    // transposes of each other and they are easy to confuse, because they
    // agree at every upright pose and differ only once tilted -- under a pure
    // roll they differ by the SIGN of the y component, so getting it backwards
    // yields a robot that falls consistently to one side and a filter that
    // looks correct on the bench.
    //
    // The authority is the sim, because the policy was trained on it:
    // bimo_biped_v6legs.xml declares <framezaxis objtype="site" objname="imu">
    // and MuJoCo's framezaxis reports the frame's z-axis in the GLOBAL frame.
    // Verified against MuJoCo directly, not read off the docs.
    //
    // Consequence, and it is a sharp one: this vector is YAW-DEPENDENT. Roll
    // 20 deg gives (0, -0.342, 0.940); the same roll at yaw +90 deg gives
    // (+0.342, 0, 0.940). Heading is not observable to a 6-axis IMU, so the
    // fusion has to dead-reckon yaw and it will drift. fusion.h explains what
    // that costs and what the yaw-invariant alternative would be.
    float up[3] = {};
    float gyro[3] = {};     // rad/s, body frame
    uint64_t t_us = 0;      // timestamp of the report
    bool valid = false;
    // For the flight recorder (main/flight_rec.h), not the policy: the
    // specific force behind this sample (m/s^2, body frame, mount applied,
    // gyro-style bias NOT subtracted -- the accelerometer has none modelled)
    // and the fused body->world quaternion (w, x, y, z) that `up` came from.
    // Default-initialised so the aggregate initialisers above stay complete.
    float accel[3] = {0.0f, 0.0f, 0.0f};
    float quat[4] = {1.0f, 0.0f, 0.0f, 0.0f};
};

// Has the IMU stopped answering? The sampler keeps handing out its last good sample, `valid` and all, so
// only the time since the last good read says so. That time is the sampler's (main/imu_sampler.h), not
// `t_us`: the stub reports no time but answers every read, so it is never lost.
// 100 ms is 25 reads missed in a row. Over the robot's 71 096 recorded armed ticks the oldest sample
// taken was 5.2 ms old (#461, docs/firmware-design.md "Fall guard").
constexpr uint32_t kLostMs = 100;
constexpr bool lost(bool valid, uint32_t age_ms) { return !valid || age_ms > kLostMs; }
// Does a good read after `silent_us` without one start again from gravity (Qmi8658Imu::read)? Only after a
// silence the armed loop has certainly seen and ended the run on. The loop looks once per 20 ms tick, so a
// gap just over kLostMs can pass between two looks (one I2C read that times out takes 100 ms): there the
// old attitude carries on, nearly right, and a fresh one would turn the heading under a running policy.
constexpr uint32_t kReseedMs = kLostMs + 50;
// A last read at or after `now_us` is no silence: the bench's `imu` and the sampler both read, and one may
// finish between the other's look at the clock and this.
constexpr bool reseed(uint64_t now_us, uint64_t last_us) {
    return now_us > last_us && now_us - last_us > kReseedMs * 1000ull;
}
// Benched in a hold, no policy runs on the attitude, and letting go drops a robot that stands: one read that
// times out must not do it.
constexpr bool lostInHold(bool valid, uint32_t age_ms) { return !valid || age_ms > kReseedMs; }
// Is its attitude good enough to arm on, or to home by itself on? Only once it has answered without a
// break for a second: the filter starts afresh after one (Qmi8658Imu::read).
constexpr uint32_t kSteadyMs = 1000;
constexpr bool steady(bool valid, uint32_t age_ms, uint32_t steady_ms) {
    return !lost(valid, age_ms) && steady_ms >= kSteadyMs;
}
// When the unbroken run of answers began that a good read at `now` belongs to: `since`, or now if this is
// the first read or the one before it is too old. ms, wrap-safe.
constexpr uint32_t steadySince(bool have, uint32_t last_ok, uint32_t since, uint32_t now) {
    return lost(have, now - last_ok) ? now : since;
}

// May a policy be armed on this IMU? The gate `run` and a wireless ARM both pass (main/cli.cpp armRefused).
enum class ArmCheck : uint8_t {
    kOk = 0,
    kStub,        // no IMU answered at boot: the stub reads level whatever the robot does
    kNoSample,    // a real one, no sample yet
    kSilent,      // lost()
    kJustBack,    // not steady() yet
};
// stub_forced (`run stub force`) lets the stub through, and nothing else.
constexpr ArmCheck armCheck(bool stub, bool stub_forced, bool have, uint32_t age_ms, uint32_t steady_ms) {
    if (stub && !stub_forced) return ArmCheck::kStub;
    if (!have) return ArmCheck::kNoSample;
    if (lost(have, age_ms)) return ArmCheck::kSilent;
    return steady(have, age_ms, steady_ms) ? ArmCheck::kOk : ArmCheck::kJustBack;
}

// Does the part still measure? One that hangs, or falls back to its reset state, goes on answering with the
// same counts. Fed every reading as it comes off the part, before bias, mount and filter (Qmi8658Imu::read).
// Frozen: the accelerometer's or the gyro's three values all unchanged for over kFrozenMs. Such a read counts
// as no answer, so lost() follows kLostMs later: 120 ms after the last new numbers.
// A still robot's numbers do repeat by chance: one pair of recorded samples in 4000, and at most three samples
// running, in 26 million (#461, docs/firmware-design.md "Silent IMU").
// By time, not by reads: `imu` on the bench reads the part faster than it measures.
class FrozenCheck {
  public:
    static constexpr uint32_t kFrozenMs = 20;      // 5 of the sampler's reads
    bool update(const float accel[3], const float gyro[3], uint64_t now_us);

  private:
    bool have_ = false;
    float last_[2][3] = {};
    uint64_t changed_us_[2] = {};
};

// Unit quaternion (w, x, y, z) describing how the sensor is mounted relative
// to the robot body frame (+x forward, +z up).
struct Mount {
    float w = 1.0f, x = 0.0f, y = 0.0f, z = 0.0f;
};

// Rotate a body-frame-relative vector by the mounting quaternion.
void applyMount(const Mount& m, const float in[3], float out[3]);

// `Sample::up` from a body->world rotation quaternion: the third COLUMN of
// R(q), i.e. the body's z-axis expressed in the world frame. Matches MuJoCo's
// framezaxis sensor. See the long note on Sample::up before touching this --
// the transpose is a different vector and a silent, one-sided failure.
void upFromQuaternion(float qw, float qx, float qy, float qz, float out[3]);

// The yaw-INVARIANT alternative: the world +z axis expressed in the body
// frame (the third ROW of R(q)) -- "projected gravity", what most locomotion
// stacks feed their policies. Not what our sim currently emits, so it is not
// what the deployed policy expects; provided so the swap is a one-line change
// in the driver if the sim ever adopts it. See fusion.h.
void projectedGravityFromQuaternion(float qw, float qx, float qy, float qz,
                                    float out[3]);

// The sim's convention with the yaw REMOVED (2026-09-03): framezaxis is the
// body z-axis in the WORLD frame, so it turns with yaw -- and in sim the yaw
// is ~0 at every reset, while on the robot the fused yaw is a free gyro
// integral that walked 66 deg in 15 min (residual z bias ~0.07 deg/s). The
// policy's tilt feedback was being rotated by an angle that drifted over
// minutes. This strips the ZYX yaw from q first, then takes the third
// column, which equals the sim's up at zero yaw exactly.
void upYawStrippedFromQuaternion(float qw, float qx, float qy, float qz,
                                 float out[3]);

class Imu {
  public:
    virtual ~Imu() = default;
    virtual bool init() = 0;
    // Non-blocking: returns the most recent fused report. false = no new data
    // (the caller reuses the previous sample; at 400 Hz reporting vs a 50 Hz
    // loop this should never happen twice in a row).
    virtual bool read(Sample& out) = 0;
    virtual const char* name() const = 0;

    void setMount(const Mount& m) { mount_ = m; }
    const Mount& mount() const { return mount_; }

  protected:
    Mount mount_;
};

// Always-level stand-in. Not a no-op: it reports valid=true so the control
// loop and CLI run end to end without the part, which is the whole point.
class StubImu : public Imu {
  public:
    bool init() override { return true; }
    bool read(Sample& out) override;
    const char* name() const override { return "stub"; }

  private:
    float up_[3] = {0.0f, 0.0f, 1.0f};
    float gyro_[3] = {0.0f, 0.0f, 0.0f};
    uint64_t t_us_ = 0;
};

}  // namespace imu
