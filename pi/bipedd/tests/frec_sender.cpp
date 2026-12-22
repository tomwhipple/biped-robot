// A board's flight recorder on a host UDP socket, for bipedd's flight-record tests (tests/test_flight.py): real
// packets, made by the firmware's own encoder (firmware/components/flightrec), sent the way flight_rec.cpp's sender
// task sends them, one datagram each. The link twin sends none.
//
//   build/bipedd/frec_sender --to HOST:PORT [--from ADDR] [--boot-id N] [--seq0 N] [--ticks N] [--period-ms N]
//                            [--dump FILE]
//
// Sends a HELLO, then --ticks TICK records (ctrl, 17 joints, values that change every tick) with an EVENT (a CLI line
// and its reply) every tenth, --period-ms apart (default 20: 50 Hz). Every packet carries the next seq of one
// counter from --seq0, the --boot-id, and t_utc_us of this host's clock. --from binds the sending socket to that
// address (any 127/8 address on loopback), to send as another host would. --dump writes each datagram sent, one per
// line in hex, in order. Exit 0 once all are sent; 1 if a send failed.
#include <arpa/inet.h>
#include <netinet/in.h>
#include <sys/socket.h>
#include <unistd.h>

#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <string>
#include <thread>

#include "flightrec/record.h"

namespace {

uint64_t utcUs() {
    return static_cast<uint64_t>(
        std::chrono::duration_cast<std::chrono::microseconds>(std::chrono::system_clock::now().time_since_epoch())
            .count());
}

uint64_t bootUs() {
    return static_cast<uint64_t>(
        std::chrono::duration_cast<std::chrono::microseconds>(std::chrono::steady_clock::now().time_since_epoch())
            .count());
}

int usage() {
    std::fprintf(stderr,
                 "usage: frec_sender --to HOST:PORT [--from ADDR] [--boot-id N] [--seq0 N] [--ticks N] "
                 "[--period-ms N] [--dump FILE]\n");
    return 2;
}

}  // namespace

int main(int argc, char** argv) {
    std::string to, from, dump;
    uint32_t boot_id = 0x5eed1234u, seq = 1;
    long ticks = 50, period_ms = 20;
    for (int i = 1; i < argc; ++i) {
        const std::string a = argv[i];
        if (i + 1 >= argc) return usage();
        const char* v = argv[++i];
        if (a == "--to") to = v;
        else if (a == "--from") from = v;
        else if (a == "--dump") dump = v;
        else if (a == "--boot-id") boot_id = static_cast<uint32_t>(std::strtoul(v, nullptr, 0));
        else if (a == "--seq0") seq = static_cast<uint32_t>(std::strtoul(v, nullptr, 0));
        else if (a == "--ticks") ticks = std::strtol(v, nullptr, 10);
        else if (a == "--period-ms") period_ms = std::strtol(v, nullptr, 10);
        else return usage();
    }
    const size_t colon = to.rfind(':');
    if (colon == std::string::npos) return usage();
    sockaddr_in dst{};
    dst.sin_family = AF_INET;
    dst.sin_port = htons(static_cast<uint16_t>(std::atoi(to.c_str() + colon + 1)));
    if (::inet_pton(AF_INET, to.substr(0, colon).c_str(), &dst.sin_addr) != 1) return usage();
    const int fd = ::socket(AF_INET, SOCK_DGRAM, 0);
    if (fd < 0) return 1;
    if (!from.empty()) {
        sockaddr_in src{};
        src.sin_family = AF_INET;
        if (::inet_pton(AF_INET, from.c_str(), &src.sin_addr) != 1 ||
            ::bind(fd, reinterpret_cast<const sockaddr*>(&src), sizeof src) != 0) {
            std::perror("frec_sender: bind --from");
            return 1;
        }
    }
    FILE* out = dump.empty() ? nullptr : std::fopen(dump.c_str(), "w");
    const uint64_t t0 = bootUs();
    int rc = 0;
    auto send = [&](const uint8_t* p, size_t n) {
        if (n == 0 ||
            ::sendto(fd, p, n, 0, reinterpret_cast<const sockaddr*>(&dst), sizeof dst) != static_cast<ssize_t>(n)) {
            std::perror("frec_sender: send");
            rc = 1;
            return;
        }
        if (out != nullptr) {
            for (size_t k = 0; k < n; ++k) std::fprintf(out, "%02x", p[k]);
            std::fputc('\n', out);
            std::fflush(out);
        }
    };
    auto header = [&]() {
        flightrec::Header h;
        h.boot_id = boot_id;
        h.seq = seq++;
        h.t_utc_us = utcUs();
        h.t_boot_us = bootUs() - t0;
        return h;
    };
    uint8_t buf[flightrec::kMaxPacket];
    {
        flightrec::Hello m;
        std::snprintf(m.fw, sizeof m.fw, "frec_sender");
        m.utc_synced = 1;
        m.enabled = 1;
        m.idle_hz = 10;
        for (int j = 0; j < flightrec::kMaxJoints; ++j) {
            m.id[j] = static_cast<uint8_t>(j + 1);
            m.fitted[j] = 1;
            m.dir[j] = static_cast<int8_t>(j % 2 == 0 ? 1 : -1);
            m.zero[j] = static_cast<int16_t>(2048 + j);
        }
        send(buf, flightrec::encodeHello(buf, sizeof buf, header(), m));
    }
    for (long i = 0; i < ticks && rc == 0; ++i) {
        flightrec::Tick t;
        t.source = flightrec::Source::kCtrl;
        t.flags = flightrec::kTfTorque | flightrec::kTfImuValid | flightrec::kTfFbRead | flightrec::kTfWrote;
        t.link_state = 2;
        t.tick = static_cast<uint32_t>(i);
        t.work_us = static_cast<uint32_t>(1500 + i % 7);
        t.njoint = flightrec::kMaxJoints;
        t.accel[2] = 9.81f;
        t.gyro[0] = 0.01f * static_cast<float>(i % 5);
        t.ctrl.cmd[0] = 0.1f;
        t.ctrl.phase = static_cast<float>(i % 50) / 50.0f;
        t.ctrl.vbat_mv = static_cast<uint16_t>(11800 - i % 3);
        for (int j = 0; j < flightrec::kMaxJoints; ++j) {
            flightrec::Joint& jt = t.joint[j];
            jt.bus = static_cast<uint8_t>(j);
            jt.flags = flightrec::kJfFbOk | flightrec::kJfGoalValid;
            jt.goal = static_cast<int16_t>(2048 + j + i);
            jt.pos = static_cast<int16_t>(2047 + j + i);
            jt.temp_c = 31;
        }
        send(buf, flightrec::encodeTick(buf, sizeof buf, header(), t));
        if (i % 10 == 9) {
            flightrec::Event e;
            e.code = flightrec::Ev::kCmd;
            flightrec::setText(e, "stat");
            send(buf, flightrec::encodeEvent(buf, sizeof buf, header(), e));
            flightrec::Event r;
            r.code = flightrec::Ev::kOut;
            flightrec::setText(r, ("stat: tick " + std::to_string(i) + "\r\n").c_str());
            send(buf, flightrec::encodeEvent(buf, sizeof buf, header(), r));
        }
        if (period_ms > 0) std::this_thread::sleep_for(std::chrono::milliseconds(period_ms));
    }
    if (out != nullptr) std::fclose(out);
    ::close(fd);
    return rc;
}
