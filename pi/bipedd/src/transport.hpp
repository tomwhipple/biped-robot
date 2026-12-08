// How bipedd's datagrams reach the control board. The link is the same frames over any carrier:
// UDP over Wi-Fi today (UdpTransport); a serial transport (the Pi's UART to the ESP32, issue #395)
// implements the same three calls.
#pragma once

#include <cstddef>
#include <cstdint>
#include <memory>
#include <string>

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
};

// The board's command port at `host:port`; its beacons arrive on local UDP `tlm_port` (the
// firmware sends them to the IP of the last valid command frame's sender, on linkproto::kTlmPort:
// firmware/main/wifi_link.cpp). The socket is bound to `tlm_port` and sends from it too; on a
// loopback board it binds 127.0.0.1, so nothing of a test leaves the machine. The host is
// resolved at open and again before a send while it does not resolve (a Pi that boots before the
// access point has a name for the board). nullptr, with the reason in `err`, when the socket
// cannot be bound.
std::unique_ptr<Transport> openUdp(const std::string& host, uint16_t port, uint16_t tlm_port,
                                   std::string& err);

}  // namespace bipedd
