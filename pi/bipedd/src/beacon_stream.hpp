// The board's beacons out of a serial byte stream (issue #395). Pure: bytes and times in, frames
// and text lines out, so tests/test_units.cpp drives it.
//
// On the header UART the board's telemetry frames share the wire with everything else UART0
// carries: the ROM's and the boot log's text, the CLI's replies and its asynchronous lines, an
// observation dump. A datagram gives UDP each frame's length; the stream does not, and a frame
// carries none. So a frame is found by its shape: the magic "BT" and the link version, then one of
// the eight lengths the protocol has (linkproto/protocol.h: 31, 35, 37, 41, 65, 69, 71, 75) whose
// CRC checks. The frame is the LONGEST length that checks, decided once kTlmLenMax bytes have
// arrived from the magic on, or once the stream has been quiet for kSettleMs:
//
//   * A shorter length checks inside a longer frame only by chance (its CRC field is data of the
//     longer frame, 1 in 65536), and a longer length checks past a shorter frame only by the same
//     chance in the bytes that follow it. Taking the longest valid one leaves the second chance,
//     which needs text or another frame right behind a beacon as well.
//   * The firmware writes each beacon in one piece (firmware/main/link_task.cpp), so a frame's bytes
//     arrive together; kSettleMs is far longer than any gap inside one at 115200 baud and far
//     shorter than the 100 ms between beacons.
//
// A LEG_ODOM=1 image sends the leg odometry's pose too, once told to (linkproto/leg_pose.h): "BO", the
// version, one length, a CRC. It comes out of next() like a beacon; the caller tells them apart.
//
// Everything that is not a frame is text: it comes out as lines (without the line end, at most
// kMaxLine characters, a longer line in pieces) for the log.
#pragma once

#include <cstddef>
#include <cstdint>
#include <string>
#include <vector>

namespace bipedd {

class BeaconStream {
public:
    static constexpr int64_t kSettleMs = 20;
    static constexpr size_t kMaxLine = 200;

    // Bytes as they arrive, and when (a monotonic clock in ms).
    void push(const uint8_t* data, size_t n, int64_t now_ms);

    // The next whole frame, copied into `out` (which holds at least linkproto::kTlmLenMax bytes);
    // returns its length, or 0 when no frame is ready yet. Call until it returns 0.
    size_t next(uint8_t* out, int64_t now_ms);

    // When next() can decide a frame that is waiting for the stream to settle, with no more bytes
    // arriving; -1 when nothing is waiting.
    int64_t deadline() const;

    // The text lines completed so far, oldest first; the list is emptied.
    std::vector<std::string> takeLines();

    // Bytes taken as text since the start (a frame's bytes are not counted).
    uint64_t textBytes() const { return text_bytes_; }

private:
    void text(uint8_t b);

    std::vector<uint8_t> buf_;   // from the first byte not yet classified
    int64_t last_rx_ms_ = 0;
    std::string line_;
    std::vector<std::string> lines_;
    uint64_t text_bytes_ = 0;
};

}  // namespace bipedd
