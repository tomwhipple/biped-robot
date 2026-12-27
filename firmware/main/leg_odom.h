// The leg odometry (components/legodom, #88) in the firmware's loops: a planar pose (x, y, yaw)
// from the servo feedback and the IMU sample a tick already holds.
//
// A BUILD OPTION, off by default (`make firmware LEG_ODOM=1`, -DBIMO_LEG_ODOM=ON;
// firmware/CMakeLists.txt): what it costs on the ESP32 has not been measured. With the option off
// every call site is an `if constexpr (odom::kFitted)` or an `#if`, leg_odom.cpp is not compiled,
// and the image is the one built without any of this.
//
// WHO CALLS IT. Whoever has just read the servos, once per read:
//   ctrl (core 1), armed     every tick, after the goals went out (ctrl_task.cpp recordFlight)
//   benchloop (core 1),      every flight-recorder read (flight_rec.cpp recordBench): each tick of a
//   benched                  `pose` or `track` stream, else the idle samples. So benched it needs `rec` on.
// It starts no bus or I2C traffic of its own. The two never run at once: ctrl ticks it only while it
// owns the bus, the bench loop only while ctrl does not (shared.h g_ctrl_owns_bus), so the estimator has
// one writer at a time and one pose that carries over from the bench to a run and back. The bench loop
// ticks it with the bench lock held, and only a holder of that lock arms (cmdMode), so ctrl cannot take
// the bus in the middle of a bench tick. ctrl itself never takes the lock (bench_loop.h).
//
// A TICK IT CANNOT USE HOLDS THE POSE, and the next good one takes up the motion in between: a leg
// servo that did not answer, no IMU sample, or one older than kImuStaleUs.
//
// THE YAW is the IMU's fused yaw (imu::Sample::quat, body -> world; + = turned left), as the record
// advises (docs/design-v6/2026-12-18-leg-odometry.md), not the tick's gyro sample. It is relative to the
// last reset and drifts with the gyro's bias. `imu bias`, `imu mount` and `imu reinit` restart the
// attitude: reset the pose after them.
//
// WHERE IT SHOWS. `stat` (pose, held ticks, cost), `stat odom reset`, `stat odom time`, and the flight
// record's `odom` events at 10 Hz; and on the link, to the commander, in a frame of its own behind each beacon
// (linkproto/leg_pose.h): on the radio unasked, on the UART tether after `stat odom tether on`. There a program
// that does not know the frame would take its bytes for the board's text; a datagram it just drops.
#pragma once
#include <stddef.h>
#include <stdint.h>

#include "obs/actuation.h"
#include "scsbus/packet.h"

#ifndef BIMO_LEG_ODOM
#define BIMO_LEG_ODOM 0
#endif

namespace robot {
namespace odom {

constexpr bool kFitted = BIMO_LEG_ODOM != 0;

enum class Loop : uint8_t { kCtrl = 0, kBench = 1 };
constexpr int kLoops = 2;

// One tick's reading, by pointer. `fb` and `ok` are per fitted slot, as the SYNC READ filled them.
struct Reading {
    int nfit = 0;
    const int* fit_bus = nullptr;           // fitted slot -> bus index
    const scsbus::Feedback* fb = nullptr;
    const bool* ok = nullptr;               // the servo answered THIS read
    const obs::Calibration* cal = nullptr;
    const float* quat = nullptr;            // imu::Sample::quat, w x y z
    bool imu_valid = false;
    int64_t imu_age_us = 0;                 // the tick's start minus the sample's own time
};

void tick(Loop loop, int64_t t0_us, const Reading& r);

// -- the CLI (housekeeping, core 0): atomics, read and written while a loop on core 1 ticks ----
struct Cost {
    uint32_t n = 0;
    uint32_t max_us = 0;
    float mean_us = 0.0f;
};

struct Status {
    float x = 0.0f, y = 0.0f, yaw = 0.0f;   // m, m, rad, since the last reset
    float share = 0.5f;                     // the left foot's share of the weight
    uint32_t ticks = 0, held = 0;           // since the last reset; held = ticks that held the pose
    bool reset_pending = false;
    Cost cost[kLoops];                      // per Loop, since the last reset: the whole of tick()
};
// Fields may tear against each other, like TelemetrySnapshot's: it is for people to read.
void getStatus(Status& out);

// Pose to zero, counters and costs too. Applied by the estimator's own writer at its next tick.
void requestReset();

// -- the link (the radio's and the tether's tasks) ----------------------------
// This moment's frame into `out` (linkproto::kLegPoseLen bytes). Returns its length, or 0: nothing to send.
size_t linkFrame(uint8_t* out, int64_t now_us);
// Whether the UART tether's commander gets it too. RAM only, off at boot.
void setTether(bool on);
bool tether();

// Time `n` ticks of a made-up walk through an estimator of its own, on the calling task: no servos, no
// IMU, nothing of the live pose. For a bare board.
Cost timeTicks(int n);

}  // namespace odom
}  // namespace robot
