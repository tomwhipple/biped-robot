// The board's flight records on the bus (robo-control docs/interfaces.md section 13, issue robo-control#134): the
// datagrams the board's flight recorder sends over UDP (firmware/main/flight_rec.h, by default to port 4220), taken
// in whole and published unparsed. This half has no bus: the plan (where to listen, whose records to take), the
// rules (size, sender, new senders) and the socket. README "Flight records on the bus".
#pragma once

#include <cstddef>
#include <cstdint>
#include <memory>
#include <set>
#include <string>
#include <utility>

#include <sys/types.h>

#include "conf.hpp"

namespace bipedd {

// The largest datagram taken: the firmware's largest packet (flightrec::kMaxPacket). Anything longer, or empty, is not
// one of its records and is dropped (counted).
size_t flightMaxDatagram();

// Whose records are taken.
enum class FlightFrom {
    kBoard,    // the board's own address (a board on UDP): its host, resolved
    kPinned,   // flight_from: that address only
    kAny,      // anyone who reaches the socket (a board on the UART, which talks over Wi-Fi only for these)
};

// What the listener does, decided at start from the board and the settings.
struct FlightPlan {
    bool on = false;
    std::string why_off;     // when !on: "no board", "flight_port = off"
    uint16_t port = 4220;
    std::string bind;        // the IPv4 address listened on
    FlightFrom from = FlightFrom::kAny;
    std::string from_host;   // kBoard: the board's host (a name or an address); kPinned: the address
    // For the log and Info.limits `flight`: "udp 0.0.0.0:4220 from anyone (the board is on the UART)", "off (...)".
    std::string describe() const;
};

// The rule: off with no board or flight_port = off. The socket listens on flight_bind, else 127.0.0.1 for a board on
// a loopback address (a test), else every address. Records are taken from flight_from when it is set, else from the
// board's address when the board is on UDP, else (the UART) from anyone, each new sender announced.
FlightPlan planFlight(const BoardAddress& board, const FlightConf& conf);

// "a.b.c.d:port" of an address and port in network order.
std::string flightAddr(uint32_t ip_net, uint16_t port_net);

// The addresses heard from, at most kMax of them (beyond that a new one is reported once, as kOverflow, and never
// stored: a flood of addresses cannot grow it).
class FlightSenders {
public:
    static constexpr size_t kMax = 32;
    enum class Seen { kFirst, kNew, kKnown, kOverflow };
    Seen note(uint32_t ip_net);
    size_t count() const { return seen_.size(); }

private:
    std::set<uint32_t> seen_;
    bool overflowed_ = false;
};

// The listening socket.
class FlightSocket {
public:
    // nullptr, with the reason in `err`, when the socket cannot be bound (another listener on the port).
    static std::unique_ptr<FlightSocket> open(const FlightPlan& plan, std::string& err);
    ~FlightSocket();
    FlightSocket(const FlightSocket&) = delete;
    FlightSocket& operator=(const FlightSocket&) = delete;

    int fd() const { return fd_; }

    struct Datagram {
        size_t len = 0;        // bytes in the buffer
        size_t wire_len = 0;   // the datagram's own length (more than len when it did not fit)
        uint32_t ip = 0;       // the sender, network order
        uint16_t port = 0;
    };
    // The next datagram into `buf`, false when none is waiting.
    bool receive(uint8_t* buf, size_t cap, Datagram& d) const;

    // Whether a datagram from `ip_net` is taken. For kBoard the board's host is resolved at open and, while it does
    // not resolve, again at most every 2 s (`now_ms`, monotonic) when a datagram comes.
    bool accepts(uint32_t ip_net, int64_t now_ms);
    // The address taken from, for messages: the board's or the pinned one, "" when anyone's.
    std::string allowed() const;

private:
    FlightSocket(int fd, FlightPlan plan) : fd_(fd), plan_(std::move(plan)) {}
    void resolveAllowed(int64_t now_ms);

    int fd_;
    FlightPlan plan_;
    bool resolved_ = false;
    uint32_t allowed_ = 0;
    int64_t next_resolve_ms_ = 0;
};

}  // namespace bipedd
