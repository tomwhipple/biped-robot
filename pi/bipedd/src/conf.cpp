#include "conf.hpp"

#include <algorithm>
#include <cerrno>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <fstream>
#include <sstream>

#include <arpa/inet.h>
#include <netinet/in.h>
#include <sys/stat.h>

namespace bipedd {

namespace {

std::string trim(const std::string& s) {
    const char* ws = " \t\r";
    const size_t a = s.find_first_not_of(ws);
    if (a == std::string::npos) return "";
    return s.substr(a, s.find_last_not_of(ws) - a + 1);
}

}  // namespace

bool validHost(const std::string& host) {
    if (host.empty() || host.size() > 253) return false;
    for (const char c : host) {
        const bool ok = (c >= 'a' && c <= 'z') || (c >= 'A' && c <= 'Z') || (c >= '0' && c <= '9') ||
                        c == '-' || c == '.';
        if (!ok) return false;
    }
    return host.front() != '-' && host.front() != '.';
}

bool validUartPath(const std::string& path) {
    if (path.size() < 2 || path.size() > 255 || path.front() != '/' || path.back() == '/') return false;
    for (const char c : path) {
        const bool ok = (c >= 'a' && c <= 'z') || (c >= 'A' && c <= 'Z') || (c >= '0' && c <= '9') ||
                        c == '/' || c == '_' || c == '-' || c == '.';
        if (!ok) return false;
    }
    return path.find("..") == std::string::npos && path.find("//") == std::string::npos;
}

bool parsePort(const std::string& s, uint16_t& out) {
    if (s.empty() || s.size() > 5 || s.find_first_not_of("0123456789") != std::string::npos) {
        return false;
    }
    const long v = std::strtol(s.c_str(), nullptr, 10);
    if (v < 1 || v > 65535) return false;
    out = static_cast<uint16_t>(v);
    return true;
}

bool validIpv4(const std::string& s) {
    in_addr a{};
    if (s.empty() || s.size() > 15 || s.find_first_not_of("0123456789.") != std::string::npos) return false;
    return ::inet_pton(AF_INET, s.c_str(), &a) == 1;
}

bool parseFlightPort(const std::string& s, FlightConf& out) {
    if (s == "off") {
        out.on = false;
        return true;
    }
    uint16_t p = 0;
    if (!parsePort(s, p)) return false;
    out.on = true;
    out.port = p;
    return true;
}

bool parseBoard(const std::string& arg, BoardAddress& out) {
    const size_t colon = arg.find(':');
    BoardAddress b;
    b.host = arg.substr(0, colon);
    if (!validHost(b.host)) return false;
    if (colon != std::string::npos && !parsePort(arg.substr(colon + 1), b.port)) return false;
    out = b;
    return true;
}

bool parseConf(const std::string& text, const std::string& path, Conf& out, std::string& err) {
    Conf c = out;
    BoardAddress& b = c.board;
    std::istringstream in(text);
    std::string raw;
    for (int n = 1; std::getline(in, raw); ++n) {
        const std::string line = trim(raw.substr(0, raw.find('#')));
        if (line.empty()) continue;
        const size_t eq = line.find('=');
        const std::string key = trim(line.substr(0, eq));
        const std::string val = eq == std::string::npos ? "" : trim(line.substr(eq + 1));
        bool ok = eq != std::string::npos;
        if (ok && key == "board_host") {
            ok = val.empty() || validHost(val);
            if (ok) b.host = val;
        } else if (ok && key == "board_port") {
            ok = parsePort(val, b.port);
        } else if (ok && key == "board_uart") {
            ok = val.empty() || validUartPath(val);
            if (ok) b.uart = val;
        } else if (ok && key == "wcli_key_file") {
            ok = val.empty() || validUartPath(val);
            if (ok) c.wcli_key_file = val;
        } else if (ok && key == "flight_port") {
            ok = parseFlightPort(val, c.flight);
        } else if (ok && (key == "flight_bind" || key == "flight_from")) {
            ok = val.empty() || validIpv4(val);
            if (ok) (key == "flight_bind" ? c.flight.bind : c.flight.from) = val;
        } else if (ok && key == "pi_halt") {
            ok = val == "on" || val == "off";
            if (ok) c.pi_halt = val == "on";
        } else {
            ok = false;
        }
        if (!ok) {
            err = path + ":" + std::to_string(n) + ": bad setting: " + line;
            return false;
        }
    }
    if (!b.host.empty() && !b.uart.empty()) {
        err = path + ": board_host and board_uart are both set: one link only";
        return false;
    }
    out = c;
    return true;
}

bool readKeyFile(const std::string& path, uint8_t key[kWcliKeyLen], std::string& err) {
    struct stat st {};
    if (::stat(path.c_str(), &st) != 0) {
        err = path + ": " + std::strerror(errno);
        return false;
    }
    if ((st.st_mode & 077) != 0) {
        char mode[8];
        std::snprintf(mode, sizeof mode, "%o", static_cast<unsigned>(st.st_mode & 0777));
        err = path + " is open to others (mode " + mode + "): chmod 600 " + path;
        return false;
    }
    std::ifstream in(path);
    if (!in) {
        err = path + ": " + std::strerror(errno);
        return false;
    }
    std::string hex;
    char ch = 0;
    while (in.get(ch) && hex.size() <= 2 * kWcliKeyLen) {
        if (ch != ' ' && ch != '\t' && ch != '\r' && ch != '\n') hex += ch;
    }
    const auto nibble = [](char h) -> int {
        if (h >= '0' && h <= '9') return h - '0';
        if (h >= 'a' && h <= 'f') return h - 'a' + 10;
        if (h >= 'A' && h <= 'F') return h - 'A' + 10;
        return -1;
    };
    bool ok = hex.size() == 2 * kWcliKeyLen;
    for (size_t i = 0; ok && i < kWcliKeyLen; ++i) {
        const int hi = nibble(hex[2 * i]);
        const int lo = nibble(hex[2 * i + 1]);
        ok = hi >= 0 && lo >= 0;
        if (ok) key[i] = static_cast<uint8_t>(hi * 16 + lo);
    }
    std::fill(hex.begin(), hex.end(), '\0');
    if (!ok) err = path + ": a Wi-Fi CLI key is " + std::to_string(2 * kWcliKeyLen) + " hex digits";
    return ok;
}

bool readConf(Conf& out, std::string& err) {
    const char* env = std::getenv("BIPED_CONF");
    const bool named = env != nullptr && *env != '\0';
    const std::string path = named ? env : "/etc/biped.conf";
    std::ifstream in(path);
    if (!in) {
        if (!named) return true;
        err = path + ": " + std::strerror(errno);
        return false;
    }
    std::ostringstream text;
    text << in.rdbuf();
    return parseConf(text.str(), path, out, err);
}

}  // namespace bipedd
