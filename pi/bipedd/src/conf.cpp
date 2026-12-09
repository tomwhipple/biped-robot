#include "conf.hpp"

#include <cerrno>
#include <cstdlib>
#include <cstring>
#include <fstream>
#include <sstream>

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
