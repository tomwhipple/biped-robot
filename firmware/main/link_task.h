#pragma once
#include <stdint.h>

namespace robot {

// Core 0. Reads UART0, splits the stream into binary command frames and CLI
// lines (linkproto::Demux), posts frames to the command mailbox and lines to
// the housekeeping task. Once a command frame has come in on UART0 it also
// beacons that commander at 10 Hz, as the Wi-Fi link does
// (linkproto::TetherCommander, issue #395).
void startLinkTask();

// Core 0, low priority. Runs CLI lines and, while UART0 has no commander,
// emits the classic 10 Hz telemetry frame there while the loop runs.
void startHousekeepingTask();

// The UART0 link's counters, for `tether`. Each field has the link task as
// its only writer; a torn read across them is a human-facing report.
struct TetherStatus {
    bool commander;        // a valid command frame has come in on UART0
    bool pose, att, pwr;   // the blocks its last frame asked for
    uint32_t rx_frames;    // valid command frames (operator stops included)
    uint32_t rx_bad;       // frames that failed to decode (CRC, version)
    uint32_t tx_tlm;       // commander beacons written
    uint32_t tx_tlm_ext;   // ... of which carried the joint block
};
void tetherGetStatus(TetherStatus& out);

// The Wi-Fi CLI's way in (wifi_cli.cpp, from the wcli task): queue one
// authenticated line, with its command seq, behind/among the tether's lines
// -- the housekeeping task runs them all, one at a time. Never blocks; false
// when the queue is full (the client is told BUSY and retries).
bool submitWifiCliLine(const char* text, uint32_t seq);

}  // namespace robot
