#include "flight.hpp"

#include <cerrno>
#include <cstring>

#include <arpa/inet.h>
#include <netdb.h>
#include <netinet/in.h>
#include <sys/socket.h>
#include <unistd.h>

#include "flightrec/record.h"

namespace bipedd {

namespace {

bool loopbackHost(const std::string& host) {
    in_addr a{};
    return host == "localhost" ||
           (::inet_pton(AF_INET, host.c_str(), &a) == 1 && (ntohl(a.s_addr) >> 24) == 127);
}

constexpr int64_t kResolveRetryMs = 2000;

}  // namespace

size_t flightMaxDatagram() { return flightrec::kMaxPacket; }

std::string FlightPlan::describe() const {
    if (!on) return "off (" + why_off + ")";
    std::string s = "udp " + bind + ":" + std::to_string(port) + " from ";
    switch (from) {
        case FlightFrom::kBoard: return s + from_host + " (the board)";
        case FlightFrom::kPinned: return s + from_host + " (flight_from)";
        case FlightFrom::kAny: break;
    }
    return s + "anyone (the board is on the UART; each new sender is announced)";
}

FlightPlan planFlight(const BoardAddress& board, const FlightConf& conf) {
    FlightPlan p;
    p.port = conf.port;
    if (!conf.on) {
        p.why_off = "flight_port = off";
        return p;
    }
    if (!board.configured()) {
        p.why_off = "no board";
        return p;
    }
    p.on = true;
    p.bind = !conf.bind.empty() ? conf.bind : (!board.serial() && loopbackHost(board.host)) ? "127.0.0.1" : "0.0.0.0";
    if (!conf.from.empty()) {
        p.from = FlightFrom::kPinned;
        p.from_host = conf.from;
    } else if (!board.serial()) {
        p.from = FlightFrom::kBoard;
        p.from_host = board.host;
    } else {
        p.from = FlightFrom::kAny;
    }
    return p;
}

std::string flightAddr(uint32_t ip_net, uint16_t port_net) {
    in_addr a{};
    a.s_addr = ip_net;
    char b[INET_ADDRSTRLEN] = {};
    ::inet_ntop(AF_INET, &a, b, sizeof b);
    return std::string(b) + ":" + std::to_string(ntohs(port_net));
}

FlightSenders::Seen FlightSenders::note(uint32_t ip_net) {
    if (seen_.count(ip_net) != 0) return Seen::kKnown;
    if (seen_.size() >= kMax) {
        if (overflowed_) return Seen::kKnown;
        overflowed_ = true;
        return Seen::kOverflow;
    }
    const bool first = seen_.empty();
    seen_.insert(ip_net);
    return first ? Seen::kFirst : Seen::kNew;
}

std::unique_ptr<FlightSocket> FlightSocket::open(const FlightPlan& plan, std::string& err) {
    if (!plan.on) {
        err = plan.describe();
        return nullptr;
    }
    const int sock = ::socket(AF_INET, SOCK_DGRAM | SOCK_CLOEXEC | SOCK_NONBLOCK, 0);
    if (sock < 0) {
        err = std::string("socket: ") + std::strerror(errno);
        return nullptr;
    }
    // Room for a few seconds of records while the loop is busy (the kernel caps it at rmem_max).
    const int rcvbuf = 1 << 20;
    (void)::setsockopt(sock, SOL_SOCKET, SO_RCVBUF, &rcvbuf, sizeof rcvbuf);
    sockaddr_in local{};
    local.sin_family = AF_INET;
    local.sin_port = htons(plan.port);
    if (::inet_pton(AF_INET, plan.bind.c_str(), &local.sin_addr) != 1 ||
        ::bind(sock, reinterpret_cast<const sockaddr*>(&local), sizeof local) != 0) {
        err = "cannot bind udp " + plan.bind + ":" + std::to_string(plan.port) + " for the flight records: " +
              std::strerror(errno) + " (tools/flight_collector.py running on this machine?)";
        ::close(sock);
        return nullptr;
    }
    std::unique_ptr<FlightSocket> s(new FlightSocket(sock, plan));
    s->resolveAllowed(0);
    return s;
}

FlightSocket::~FlightSocket() { ::close(fd_); }

bool FlightSocket::receive(uint8_t* buf, size_t cap, Datagram& d) const {
    sockaddr_in from{};
    socklen_t flen = sizeof from;
    // MSG_TRUNC: the datagram's own length, even when it is longer than the buffer.
    const ssize_t n = ::recvfrom(fd_, buf, cap, MSG_DONTWAIT | MSG_TRUNC, reinterpret_cast<sockaddr*>(&from), &flen);
    if (n < 0) return false;
    d.wire_len = static_cast<size_t>(n);
    d.len = d.wire_len < cap ? d.wire_len : cap;
    d.ip = from.sin_family == AF_INET ? from.sin_addr.s_addr : 0;
    d.port = from.sin_family == AF_INET ? from.sin_port : 0;
    return true;
}

void FlightSocket::resolveAllowed(int64_t now_ms) {
    if (resolved_ || plan_.from == FlightFrom::kAny) return;
    next_resolve_ms_ = now_ms + kResolveRetryMs;
    addrinfo hints{};
    hints.ai_family = AF_INET;
    hints.ai_socktype = SOCK_DGRAM;
    addrinfo* res = nullptr;
    if (::getaddrinfo(plan_.from_host.c_str(), nullptr, &hints, &res) != 0 || res == nullptr) return;
    sockaddr_in sin{};
    std::memcpy(&sin, res->ai_addr, sizeof sin);
    ::freeaddrinfo(res);
    allowed_ = sin.sin_addr.s_addr;
    resolved_ = true;
}

bool FlightSocket::accepts(uint32_t ip_net, int64_t now_ms) {
    if (plan_.from == FlightFrom::kAny) return true;
    if (!resolved_ && now_ms >= next_resolve_ms_) resolveAllowed(now_ms);
    return resolved_ && ip_net == allowed_;
}

std::string FlightSocket::allowed() const {
    if (plan_.from == FlightFrom::kAny) return "";
    if (!resolved_) return plan_.from_host + " (not resolved yet)";
    in_addr a{};
    a.s_addr = allowed_;
    char b[INET_ADDRSTRLEN] = {};
    ::inet_ntop(AF_INET, &a, b, sizeof b);
    return b;
}

}  // namespace bipedd
