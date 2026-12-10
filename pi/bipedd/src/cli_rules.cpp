#include "cli_rules.hpp"

#include <cstdio>
#include <vector>

#include "linkproto/protocol.h"

namespace bipedd {

std::string cliLineProblem(const std::string& text) {
    if (text.empty()) return "an empty line";
    if (text.size() > kCliMaxLine) {
        return std::to_string(text.size()) + " characters, more than the board's " + std::to_string(kCliMaxLine);
    }
    for (const char c : text) {
        const auto u = static_cast<unsigned char>(c);
        if (u < 0x20 || u > 0x7e) {
            char b[8];
            std::snprintf(b, sizeof b, "0x%02x", static_cast<unsigned>(u));
            return std::string("a character that is not printable ASCII (") + b + ")";
        }
    }
    if (text.size() >= 2 && static_cast<uint8_t>(text[0]) == linkproto::kMagicCmd[0] &&
        static_cast<uint8_t>(text[1]) == linkproto::kMagicCmd[1]) {
        return "it starts \"BM\", which the board takes for a command frame";
    }
    return "";
}

std::string cliSecret(const std::string& text) {
    std::vector<std::string> t;
    std::string word;
    for (const char c : text + " ") {
        if (c == ' ' || c == '\t') {
            if (!word.empty()) t.push_back(word);
            word.clear();
        } else {
            word += c;
        }
    }
    if (t.size() >= 3 && t[0] == "wcli" && t[1] == "key" && t[2] != "clear") return "wcli key <redacted>";
    if (t.size() >= 3 && t[0] == "wifi") return "wifi " + t[1] + " <redacted>";
    return "";
}

std::string serialCliBytes(const std::string& text) {
    std::string out(linkproto::kCmdLenExt, '\n');
    out += text;
    out += '\n';
    return out;
}

bool CliRate::allow(int64_t now_ms) {
    while (!sent_.empty() && now_ms - sent_.front() >= kCliWindowMs) sent_.pop_front();
    if (sent_.size() >= static_cast<size_t>(kCliLinesPerWindow)) return false;
    sent_.push_back(now_ms);
    return true;
}

}  // namespace bipedd
