// The board's command line on the bus (robo-control docs/interfaces.md section 12, robo-control#132): what bipedd
// lets through to the ESP32's CLI and the bytes it puts on the board's UART0. Pure: tests/test_units.cpp drives it.
// Who may send a line at all is robo-control's rule (robo::ControlLease::accept_cli), not this file's.
#pragma once

#include <cstddef>
#include <cstdint>
#include <deque>
#include <string>

#include "linkproto/framing.h"

namespace bipedd {

// The longest line the board's CLI takes: the tether's line buffer (linkproto::kMaxCliLine; the Wi-Fi CLI's
// wcli::kMaxLine is held equal to it by a static_assert in firmware/main/wifi_cli.cpp). Info.limits cli_max_line.
constexpr size_t kCliMaxLine = linkproto::kMaxCliLine;
// At most this many lines in any kCliWindowMs: a person types far slower, and a flood of text on the UART would
// crowd out the command frames that share it.
constexpr int kCliLinesPerWindow = 10;
constexpr int64_t kCliWindowMs = 1000;

// Why `text` cannot go to the board as one CLI line, or "" when it can: empty; longer than kCliMaxLine; anything
// but printable ASCII (a control character or line end would split it or reach the CLI as a key, a byte above 126
// is not the CLI's); or starting "BM", which the board's demux takes for the magic of a command frame
// (linkproto::Demux), so it would never reach the CLI.
std::string cliLineProblem(const std::string& text);

// The redacted form of a line that carries a secret, or "" when it carries none: `wcli key <hex>` (the Wi-Fi CLI's
// key; `wcli key clear` is none) and `wifi <ssid> <psk>`. The same tokens and words as link/wcliproto.py secret_line
// and the firmware's wcli::redactForLog. A line on the bus is recorded, so bipedd never relays one: it is typed on
// the USB tether.
std::string cliSecret(const std::string& text);

// Why `text` may not go to the board over the header UART in the robot's present mode, or "" when it may. On the
// UART a relayed line is a tether line (the CLI cannot tell them apart), so bipedd applies here what the board's
// Wi-Fi CLI applies to its own lines (firmware/components/wcli/policy.cpp; a line to the Wi-Fi CLI needs no such
// check here, the board makes it):
// - `run` (the first word, any arguments; words split at spaces and tabs, as the firmware's CLI does) never goes:
//   on the tether it arms the robot behind bipedd's arm level L. Arming is the `arm` channel's 0 -> 1 edge.
// - while `running` (bipedd holds L == 1, or the latest beacon's state is anything but BENCH: the firmware's own
//   "armed" for its Wi-Fi CLI, firmware/main/wifi_cli.cpp), only what wcli::classify(text, true) allows goes:
//   the status reads. Everything else is the commander's business, or the tether's.
// Benched, every other line goes, as on the tether (`bench` included).
std::string cliModeProblem(const std::string& text, bool running);

// The bytes that put `text` on UART0 as one CLI line: kCmdLenExt line ends first, then the line, then a line end.
// The leading ends complete anything the board's demux still holds (even a command frame cut short by a failed
// write takes at most kCmdLenExt bytes to finish) and are otherwise blank lines, which the demux ignores; so the
// line always starts a line of its own and never lands inside a frame.
std::string serialCliBytes(const std::string& text);

// At most kCliLinesPerWindow lines in any kCliWindowMs.
class CliRate {
public:
    // True, and counted, when a line at now_ms is within the rate.
    bool allow(int64_t now_ms);

private:
    std::deque<int64_t> sent_;
};

}  // namespace bipedd
