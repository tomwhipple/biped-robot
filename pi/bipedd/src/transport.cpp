#include "transport.hpp"

#include <algorithm>
#include <cerrno>
#include <chrono>
#include <cstring>
#include <utility>

#include <arpa/inet.h>
#include <fcntl.h>
#include <netdb.h>
#include <poll.h>
#include <netinet/in.h>
#include <sys/ioctl.h>
#include <sys/socket.h>
#include <termios.h>
#include <unistd.h>

#include "beacon_stream.hpp"
#include "cli_rules.hpp"
#include "linkproto/protocol.h"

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

int64_t nowMs() {
    return std::chrono::duration_cast<std::chrono::milliseconds>(
               std::chrono::steady_clock::now().time_since_epoch())
        .count();
}

// Opens and configures the board's serial device: raw 8N1 at kSerialBaud, no flow control, no
// modem control, no hang-up on close, exclusive. -1, with the reason in `err`, on failure.
int openTty(const std::string& path, std::string& err) {
    const int fd = ::open(path.c_str(), O_RDWR | O_NOCTTY | O_NONBLOCK | O_CLOEXEC);
    if (fd < 0) {
        err = "cannot open " + path + ": " + std::strerror(errno);
        return -1;
    }
    termios tio{};
    if (::tcgetattr(fd, &tio) != 0) {
        err = path + " is not a serial device: " + std::strerror(errno);
        ::close(fd);
        return -1;
    }
    ::cfmakeraw(&tio);
    tio.c_cflag &= ~static_cast<tcflag_t>(CSTOPB | PARENB | CRTSCTS | HUPCL | CSIZE);
    tio.c_cflag |= CS8 | CLOCAL | CREAD;
    // VMIN 1: with O_NONBLOCK a read of nothing is EAGAIN, so 0 means a hang-up (VMIN 0 would
    // return 0 for nothing as well).
    tio.c_cc[VMIN] = 1;
    tio.c_cc[VTIME] = 0;
    static_assert(kSerialBaud == 115200, "the speed constant below is B115200");
    ::cfsetispeed(&tio, B115200);
    ::cfsetospeed(&tio, B115200);
    if (::tcsetattr(fd, TCSANOW, &tio) != 0) {
        err = "cannot set up " + path + ": " + std::strerror(errno);
        ::close(fd);
        return -1;
    }
    (void)::ioctl(fd, TIOCEXCL);     // no second opener (root aside) while bipedd has it
    (void)::tcflush(fd, TCIFLUSH);   // what came before bipedd is not for it
    return fd;
}

class SerialTransport : public Transport {
public:
    SerialTransport(int fd, std::string path, std::function<void(const std::string&)> log)
        : fd_(fd), path_(std::move(path)), log_(std::move(log)) {}
    SerialTransport(const SerialTransport&) = delete;
    SerialTransport& operator=(const SerialTransport&) = delete;
    ~SerialTransport() override {
        if (fd_ >= 0) ::close(fd_);
    }

    int fd() const override { return fd_; }

    bool send(const uint8_t* data, size_t len, std::string& err) override {
        if (fd_ < 0) {
            err = "serial " + path_ + " is not open (it hung up; opening it again every second)";
            return false;
        }
        // A newline first: the board's demux takes "BM" as a frame only at the start of a line, so
        // whatever noise came before, this frame starts one (linkproto/framing.h).
        uint8_t wire[1 + linkproto::kCmdLenExt];
        if (len > linkproto::kCmdLenExt) {
            err = "frame too long for the serial link";
            return false;
        }
        wire[0] = '\n';
        std::memcpy(wire + 1, data, len);
        const ssize_t n = ::write(fd_, wire, len + 1);
        if (n == static_cast<ssize_t>(len + 1)) return true;
        const int e = errno;
        err = n < 0 ? "write " + path_ + ": " + std::strerror(e) : "write " + path_ + ": short write";
        if (n < 0 && e != EAGAIN && e != EINTR) hangUp(nowMs(), std::strerror(e));
        return false;
    }

    bool sendCliLine(const std::string& text, std::string& err) override {
        if (fd_ < 0) {
            err = "serial " + path_ + " is not open (it hung up; opening it again every second)";
            return false;
        }
        // Written whole before anything else goes out: a line cut short would reach the CLI as another line
        // (a `cal set 3 0.25` as `cal set 3 0.2`). The device drains at the baud rate, a line in ~20 ms.
        const std::string bytes = serialCliBytes(text);
        size_t done = 0;
        const int64_t give_up = nowMs() + kCliWriteMs;
        while (done < bytes.size()) {
            const ssize_t n = ::write(fd_, bytes.data() + done, bytes.size() - done);
            if (n > 0) {
                done += static_cast<size_t>(n);
                continue;
            }
            const int e = errno;
            if (n < 0 && e != EAGAIN && e != EINTR) {
                err = "write " + path_ + ": " + std::strerror(e);
                hangUp(nowMs(), std::strerror(e));
                break;
            }
            const int64_t left = give_up - nowMs();
            if (left <= 0) {
                err = "write " + path_ + ": the device took nothing for " + std::to_string(kCliWriteMs) + " ms";
                break;
            }
            pollfd p{fd_, POLLOUT, 0};
            (void)::poll(&p, 1, static_cast<int>(left));
        }
        if (done == bytes.size()) return true;
        if (done > linkproto::kCmdLenExt) {
            // Part of the line went out; the next frame's line end will end it on the board.
            err += " (" + std::to_string(done - linkproto::kCmdLenExt) + " of the line's " +
                   std::to_string(text.size()) + " characters went out: the board may run that part)";
        }
        return false;
    }

    std::vector<std::string> takeText() override {
        std::vector<std::string> out;
        out.swap(text_);
        return out;
    }

    ssize_t receive(uint8_t* buf, size_t cap, bool& from_board) override {
        from_board = true;   // one peer on a wire
        const int64_t now = nowMs();
        if (fd_ < 0 && now >= reopen_ms_) reopen(now);
        if (fd_ >= 0) {
            uint8_t chunk[512];
            for (int i = 0; i < 16; ++i) {
                const ssize_t n = ::read(fd_, chunk, sizeof chunk);
                if (n > 0) {
                    stream_.push(chunk, static_cast<size_t>(n), now);
                    continue;
                }
                if (n < 0 && (errno == EAGAIN || errno == EINTR)) break;
                // 0 or an error other than "nothing yet": the other end hung up.
                hangUp(now, n == 0 ? "end of file" : std::strerror(errno));
                break;
            }
        }
        logText(now);
        if (cap < linkproto::kTlmLenMax) return -1;
        const size_t n = stream_.next(buf, now);
        logText(now);
        return n > 0 ? static_cast<ssize_t>(n) : -1;
    }

    std::string describe() const override {
        return "serial " + path_ + " at " + std::to_string(kSerialBaud) + " baud";
    }

    int64_t pendingMs() const override {
        const int64_t now = nowMs();
        const int64_t d = fd_ < 0 ? reopen_ms_ : stream_.deadline();
        return d < 0 ? -1 : std::max<int64_t>(0, d - now);
    }

private:
    void hangUp(int64_t now, const std::string& why) {
        log_("serial " + path_ + " hung up (" + why + "): opening it again every second");
        ::close(fd_);
        fd_ = -1;
        reopen_ms_ = now + 1000;
    }

    void reopen(int64_t now) {
        std::string err;
        fd_ = openTty(path_, err);
        if (fd_ < 0) {
            reopen_ms_ = now + 1000;
            if (err != last_reopen_err_) log_(err);
            last_reopen_err_ = err;
            return;
        }
        last_reopen_err_.clear();
        log_("serial " + path_ + " is open again");
    }

    // The board's text, to the log: at most kSerialTextLogMax lines in any 10 s window. Every line is kept for
    // takeText (the bus), up to kTextQueueMax.
    void logText(int64_t now) {
        for (const std::string& line : stream_.takeLines()) {
            if (text_.size() < kTextQueueMax) text_.push_back(line);
            if (now - window_ms_ >= 10000) {
                if (dropped_ > 0) {
                    log_(std::to_string(dropped_) + " more lines from the board were not logged");
                }
                window_ms_ = now;
                logged_ = 0;
                dropped_ = 0;
            }
            if (logged_ < kSerialTextLogMax) {
                ++logged_;
                log_("board: " + line);
            } else {
                ++dropped_;
            }
        }
    }

    int fd_;
    std::string path_;
    std::function<void(const std::string&)> log_;
    BeaconStream stream_;
    std::vector<std::string> text_;
    int64_t reopen_ms_ = 0;
    std::string last_reopen_err_;
    int64_t window_ms_ = -10000;
    int logged_ = 0;
    uint64_t dropped_ = 0;
};

}  // namespace

std::unique_ptr<Transport> openSerial(const std::string& path, std::function<void(const std::string&)> log,
                                      std::string& err) {
    const int fd = openTty(path, err);
    if (fd < 0) return nullptr;
    return std::make_unique<SerialTransport>(fd, path, std::move(log));
}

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
