// UART0 byte-stream demultiplexer: binary link frames vs. ASCII CLI lines,
// and the tether's commander (issue #395).
//
// The tethered path (docs/control-channel.md: "identical framing over UDP and
// over UART0") and the bring-up CLI both want UART0 -- the USB-serial port and
// the 40-pin header's P_TX/P_RX, which share it -- and the board has exactly
// one. Rather than a modal switch that can be left in the wrong state, this
// splits the stream by shape:
//
//   * at the start of a line, the two bytes 'B','M' begin a binary command
//     frame -- capture it, hand it to decodeCommand()
//   * anything else accumulates until '\n' and is handed to the CLI
//
// A command frame is 14 B or 24 B and carries no length, which a datagram
// gives UDP for free. On the stream the rule is: after 14 bytes, if they
// decode as a 14 B frame (magic, version, CRC), the frame is those 14 bytes;
// otherwise it runs to 24. A 24 B frame whose first 14 bytes happen to carry
// a valid CRC (about 1 in 65536) would be cut short by that rule, so a sender
// on the stream never sends one: it takes the next seq instead
// (extFrameSplits() below; pi/bipedd does it for every frame it sends).
//
// The false-positive risk is a CLI line literally starting with "BM"; none of
// our commands do, and decodeCommand()'s CRC rejects the frame anyway (the
// bytes are then reported as a bad frame, not silently executed). Pure and
// host-tested for exactly that reason.
#pragma once
#include <stddef.h>
#include <stdint.h>

#include "linkproto/protocol.h"

namespace linkproto {

// Long enough for a 17-target `pose` line with its mode and tuning tokens.
constexpr size_t kMaxCliLine = 192;

// True when the first kCmdLen bytes of this kCmdLenExt frame decode as a
// 14 B frame of their own: the stream would split it there (the rule above).
// A stream sender re-encodes such a frame with the next seq.
bool extFrameSplits(const uint8_t* frame);

class Demux {
  public:
    enum class Event : uint8_t {
        kNone = 0,
        kFrame,     // frame() holds frameLen() bytes (kCmdLen or kCmdLenExt)
        kLine,      // line() holds a NUL-terminated command line
        kOverflow,  // the line buffer filled up; contents were dropped
    };

    // Feed one byte. Returns what (if anything) that byte completed.
    Event push(uint8_t b);

    const uint8_t* frame() const { return buf_; }
    size_t frameLen() const { return frame_len_; }
    const char* line() const { return reinterpret_cast<const char*>(buf_); }

    void reset() { n_ = 0; line_len_ = 0; frame_len_ = 0; in_frame_ = false; }

  private:
    uint8_t buf_[kMaxCliLine + 1] = {};
    size_t n_ = 0;            // bytes held in buf_
    size_t line_len_ = 0;     // set when kLine is returned
    size_t frame_len_ = 0;    // set when kFrame is returned
    bool in_frame_ = false;

    static_assert(kMaxCliLine + 1 >= kCmdLenExt, "buffer must hold a full frame");
};

// The tether's commander (issue #395): the beacon rule of UART0.
//
// Without a commander the tether stays exactly as it always was: the classic
// 31 B beacon while the loop is armed (kRun), nothing while benched, so a
// console on the USB port sees its CLI text and nothing else. The first
// CRC-valid command frame on the stream makes a commander of whatever is on
// the other end (the Pi on the header, bipedd), and from then on the tether
// beacons at 10 Hz in every mode -- benched too, with the bench diagnostic --
// with the blocks that commander's LAST frame asked for, exactly as
// wifi_link.cpp answers its commander. There is one peer on a wire, so the
// commander is never forgotten until the board restarts.
//
// The request bits are LEVELS read from one frame and replaced together (the
// Commander rule of wifi_link.cpp): a block is beaconed only to a commander
// whose last frame asked for it. An operator stop (kFlagStop) counts as a
// frame here too, as it does over UDP.
class TetherCommander {
  public:
    struct Ask {
        bool pose = false;
        bool att = false;
        bool pwr = false;
    };

    void onFrame(const Command& c) {
        have_ = true;
        ask_ = Ask{c.pose(), c.att(), c.pwr()};
    }
    // A commander is on the tether: its beacon (every mode, the asked blocks)
    // is the tether's only one.
    bool present() const { return have_; }
    // What the commander asked for; nothing without one.
    Ask ask() const { return have_ ? ask_ : Ask{}; }
    // The classic beacon (31 B, while the loop runs) goes out only while no
    // commander is present: the tether as it was before #395.
    static bool classicBeacon(bool present, bool run) { return !present && run; }

  private:
    bool have_ = false;
    Ask ask_{};
};

}  // namespace linkproto
