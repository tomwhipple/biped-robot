// The leg odometry's pose on the link (#88): a frame of its own, robot -> commander, beside the
// telemetry beacon. C++ port of link/protocol.py's encode_leg_pose / decode_leg_pose; the format is
// docs/control-channel.md "The leg-odometry pose".
//
// A FRAME AND NOT A TELEMETRY BLOCK. Blocks are requested, because every client drops a beacon whose
// length it does not know, and the command's flag byte has no bit left to ask for one with. A frame with
// its own magic needs no asking: a client that does not know it drops that frame and still reads
// every beacon. Only a LEG_ODOM=1 image (main/leg_odom.h) sends it.
//
// | off | size | field                                                            |
// |   0 |    2 | "BO"                                                             |
// |   2 |    1 | version (kVersion)                                               |
// |   3 |    1 | flags: bit 0 VALID; the others are sent 0 and ignored            |
// |   4 |    4 | epoch u32: another value = the pose restarted from (0, 0, 0)     |
// |   8 |    8 | t_us u64: the pose's reading, us since the Unix epoch; 0 unsynced |
// |  16 |    2 | age_ms u16: the pose's age when the frame was built; 65535 = that or more |
// |  18 |    4 | x i32, um                                                        |
// |  22 |    4 | y i32, um                                                        |
// |  26 |    4 | yaw i32, urad, not wrapped                                       |
// |  30 |    2 | crc16 over everything before it                                  |
#pragma once
#include <math.h>
#include <stddef.h>
#include <stdint.h>

#include "linkproto/protocol.h"

namespace linkproto {

constexpr uint8_t kMagicLegPose[2] = {'B', 'O'};
constexpr size_t kLegPoseLen = 32;             // no telemetry length, so neither decoder takes the other's
constexpr uint8_t kLegPoseValid = 1u << 0;
constexpr uint16_t kLegPoseAgeMax = 65535;

struct LegPose {
    // False: the estimator has used no reading in this epoch, so there is no pose, and x, y and yaw are
    // NaN (on the wire 0, which must not be read as one).
    bool valid = false;
    uint32_t epoch = 0;
    uint64_t t_us = 0;
    uint16_t age_ms = kLegPoseAgeMax;
    // The torso in the floor frame of the epoch's first reading: m, x forward and y left at that reading,
    // rad, + = turned left.
    float x = NAN;
    float y = NAN;
    float yaw = NAN;
};

// Writes kLegPoseLen bytes and returns that. A pose with a component that is not finite goes out as no pose.
size_t encodeLegPose(uint8_t* out, const LegPose& p);
// kOk, or why not; `out` is written only on kOk.
Err decodeLegPose(const uint8_t* buf, size_t len, LegPose& out);

}  // namespace linkproto
