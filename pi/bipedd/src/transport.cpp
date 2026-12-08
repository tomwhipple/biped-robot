#include "transport.hpp"

#include <cerrno>
#include <cstring>
#include <utility>

#include <arpa/inet.h>
#include <fcntl.h>
#include <netdb.h>
#include <netinet/in.h>
#include <sys/socket.h>
#include <unistd.h>

namespace bipedd {

namespace {

// The first IPv4 address of `host`, or false.
bool resolve(const std::string& host, in_addr& out, std::string& err) {
    addrinfo hints{};
    hints.ai_family = AF_INET;
    hints.ai_socktype = SOCK_DGRAM;
    addrinfo* res = nullptr;
    const int rc = ::getaddrinfo(host.c_str(), nullptr, &hints, &res);
    if (rc != 0 || res == nullptr) {
        err = "cannot resolve " + host + ": " + ::gai_strerror(rc);
        return false;
    }
    sockaddr_in sin{};
    std::memcpy(&sin, res->ai_addr, sizeof sin);
    out = sin.sin_addr;
    ::freeaddrinfo(res);
    return true;
}

bool isLoopback(const std::string& host) {
    in_addr a{};
    return host == "localhost" ||
           (::inet_pton(AF_INET, host.c_str(), &a) == 1 && (ntohl(a.s_addr) >> 24) == 127);
}

class UdpTransport : public Transport {
public:
    UdpTransport(int fd, std::string host, uint16_t port, uint16_t tlm_port)
        : fd_(fd), host_(std::move(host)), port_(port), tlm_port_(tlm_port) {}
    UdpTransport(const UdpTransport&) = delete;
    UdpTransport& operator=(const UdpTransport&) = delete;
    ~UdpTransport() override { ::close(fd_); }

    int fd() const override { return fd_; }

    bool send(const uint8_t* data, size_t len, std::string& err) override {
        if (!resolved_ && !resolveBoard(err)) return false;
        sockaddr_in to{};
        to.sin_family = AF_INET;
        to.sin_port = htons(port_);
        to.sin_addr = board_;
        const ssize_t n =
            ::sendto(fd_, data, len, 0, reinterpret_cast<const sockaddr*>(&to), sizeof to);
        if (n != static_cast<ssize_t>(len)) {
            err = std::string("sendto ") + host_ + ": " + std::strerror(errno);
            return false;
        }
        return true;
    }

    ssize_t receive(uint8_t* buf, size_t cap, bool& from_board) override {
        sockaddr_in from{};
        socklen_t flen = sizeof from;
        const ssize_t n =
            ::recvfrom(fd_, buf, cap, MSG_DONTWAIT, reinterpret_cast<sockaddr*>(&from), &flen);
        if (n < 0) return -1;
        from_board = resolved_ && from.sin_family == AF_INET && from.sin_addr.s_addr == board_.s_addr;
        return n;
    }

    std::string describe() const override {
        return "udp " + host_ + ":" + std::to_string(port_) + ", beacons on :" +
               std::to_string(tlm_port_);
    }

    bool resolveBoard(std::string& err) {
        resolved_ = resolve(host_, board_, err);
        return resolved_;
    }

private:
    int fd_;
    std::string host_;
    uint16_t port_;
    uint16_t tlm_port_;
    bool resolved_ = false;
    in_addr board_{};
};

}  // namespace

std::unique_ptr<Transport> openUdp(const std::string& host, uint16_t port, uint16_t tlm_port,
                                   std::string& err) {
    const int fd = ::socket(AF_INET, SOCK_DGRAM | SOCK_CLOEXEC | SOCK_NONBLOCK, 0);
    if (fd < 0) {
        err = std::string("socket: ") + std::strerror(errno);
        return nullptr;
    }
    sockaddr_in local{};
    local.sin_family = AF_INET;
    local.sin_port = htons(tlm_port);
    local.sin_addr.s_addr = htonl(isLoopback(host) ? INADDR_LOOPBACK : INADDR_ANY);
    if (::bind(fd, reinterpret_cast<const sockaddr*>(&local), sizeof local) != 0) {
        err = "cannot bind udp :" + std::to_string(tlm_port) + " for the beacons: " +
              std::strerror(errno) + " (another commander on this machine?)";
        ::close(fd);
        return nullptr;
    }
    auto t = std::make_unique<UdpTransport>(fd, host, port, tlm_port);
    std::string ignored;
    t->resolveBoard(ignored);   // retried before each send until it resolves
    return t;
}

}  // namespace bipedd
