// How bipedd's frames reach the control board. The link is the same frames over any carrier: UDP
// over Wi-Fi (openUdp), or the Pi's header UART to the ESP32's UART0 (openSerial, issue #395).
#pragma once

#include <cstddef>
#include <cstdint>
#include <functional>
#include <memory>
#include <string>
#include <vector>

#include <sys/types.h>

namespace bipedd {

class Transport {
public:
    virtual ~Transport() = default;
    // A file descriptor that polls readable when receive() has something.
    virtual int fd() const = 0;
    // One command frame to the board. False, with the reason in `err`, when it did not go out.
    virtual bool send(const uint8_t* data, size_t len, std::string& err) = 0;
    // The next datagram, or -1 when none is waiting. `from_board` says whether it came from the
    // board (UDP: the board's address); one that did not is counted and dropped by the caller.
    virtual ssize_t receive(uint8_t* buf, size_t cap, bool& from_board) = 0;
    // For the log and Info: where the board is and where its beacons arrive.
    virtual std::string describe() const = 0;
    // Milliseconds until receive() may have something although fd() has not turned readable (a
    // serial frame waiting for the stream to settle, a device to open again); -1 when only a
    // readable fd() brings anything. The caller polls no longer than this and then calls receive().
    virtual int64_t pendingMs() const { return -1; }
    // One line for the board's command line, `text` already checked (cli_rules.hpp cliLineProblem), written whole
    // between frames. False, with the reason in `err`, when it did not go out. Only the serial board takes one: over
    // UDP the board's command line is its authenticated Wi-Fi CLI (firmware/main/wifi_cli.h), not this link.
    virtual bool sendCliLine(const std::string& text, std::string& err) {
        (void)text;
        err = "this link carries no command line";
        return false;
    }
    // The board's text lines received since the last call, oldest first (serial only: the CLI's replies, its
    // asynchronous lines, the boot log), each without its line end. At most kTextQueueMax are kept.
    virtual std::vector<std::string> takeText() { return {}; }
};

constexpr size_t kTextQueueMax = 1000;

// The board's command port at `host:port`; its beacons arrive on local UDP `tlm_port` (the
// firmware sends them to the IP of the last valid command frame's sender, on linkproto::kTlmPort:
// firmware/main/wifi_link.cpp). The socket is bound to `tlm_port` and sends from it too; on a
// loopback board it binds 127.0.0.1, so nothing of a test leaves the machine. The host is
// resolved at open and again before a send while it does not resolve (a Pi that boots before the
// access point has a name for the board). nullptr, with the reason in `err`, when the socket
// cannot be bound.
std::unique_ptr<Transport> openUdp(const std::string& host, uint16_t port, uint16_t tlm_port,
                                   std::string& err);

// The board on a serial device: the Pi's /dev/serial0, wired to the ESP32's UART0 through the
// 40-pin header (P_TX/P_RX). Raw 8N1 at kSerialBaud, no flow control, no hang-up on close, and
// TIOCEXCL, so no other program opens the device while bipedd has it.
//
// The wire is UART0's: command frames go out as they do over UDP, each after a '\n', so a frame
// always starts a line for the board's demux (linkproto::Demux), whatever came before it. The
// board's beacons come back among text (its boot log, CLI replies), and BeaconStream finds them;
// every text line is logged ("board: ..."), at most kSerialTextLogMax lines per 10 s, and handed to bipedd whole
// (takeText) for the bus. A CLI line goes out as serialCliBytes, in one write that is finished, waiting for the
// device at most kCliWriteMs, before anything else is written: frames and lines never interleave. A serial line has
// one peer: everything that decodes is from the board.
//
// A device that hangs up (a USB adapter unplugged, a pty's master closed) is closed and opened
// again every second until it is back. nullptr, with the reason in `err`, when the device cannot be
// opened or is not a terminal at start. `log` takes one line at a time.
constexpr unsigned kSerialBaud = 115200;   // firmware/main/board.h kHostBaud
constexpr int kSerialTextLogMax = 20;
constexpr int kCliWriteMs = 200;
std::unique_ptr<Transport> openSerial(const std::string& path, std::function<void(const std::string&)> log,
                                      std::string& err);

}  // namespace bipedd
