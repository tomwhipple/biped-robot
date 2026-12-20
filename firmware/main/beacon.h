// The telemetry beacon a link channel sends its commander: one assembly for
// the radio (wifi_link.cpp) and the UART tether's commander (link_task.cpp,
// issue #395), so both answer the same request with the same bytes.
//
// What goes in (docs/control-channel.md): the base frame from the control
// loop's snapshot; BENCH and the bench diagnostic in seq_echo while the loop
// is benched; and only the blocks the commander's last frame asked for --
// the torso up vector (ATT), the power block (PWR), and the joint angles
// (POSE) only while they are fresh. Every value is a single atomic load; a
// torn read across them is a 10 Hz report (the TelemetrySnapshot rule).
//
// One Beacon per channel: it keeps that channel's own freshness state (the
// INA219's read count, the pose publish count it last sent), so a pose sent
// on one channel is still fresh for the other.
#pragma once
#include <stddef.h>
#include <stdint.h>

namespace robot {

class Beacon {
  public:
    struct Ask {
        bool pose = false;
        bool att = false;
        bool pwr = false;
    };

    // Assembles this beacon into `wire`, which must hold
    // linkproto::kTlmLenMax bytes, and returns its length -- USE IT: a
    // hard-coded kTlmLen truncates a long frame and every CRC downstream
    // fails. `joints` says whether it carried the joint block. now_us is
    // esp_timer_get_time().
    size_t build(uint8_t* wire, const Ask& ask, int64_t now_us, bool& joints);

  private:
    // The INA219's read count, as last seen, and when it last moved: the
    // beacon's pack_mv is 0 once it has not moved for 1 s, whatever g_pack_mv
    // still holds (the bench loop zeroes that, but not while a long CLI
    // command holds the bench lock).
    uint32_t pack_reads_seen_ = 0;
    int64_t pack_moved_us_ = -10 * 1000 * 1000;
    // The g_joint_pose publish count of the last pose this channel beaconed.
    // The loop publishes at 50 Hz and a beacon goes out at 10 Hz, so while
    // armed the count always moves between beacons; the same value twice
    // means ctrl is benched (the CLI owns the bus, nothing is measured) and
    // the beacon drops back to a frame without joints rather than send a
    // stale pose as if it were fresh. joints=() on the client is the honest
    // "no pose".
    uint32_t pose_seq_sent_ = 0;
};

}  // namespace robot
