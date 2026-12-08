// bipedd's settings: the command line and /etc/biped.conf (or the file $BIPED_CONF names).
// Pure: parsing takes text and returns an error string, so tests/test_units.cpp drives it.
#pragma once

#include <cstdint>
#include <string>

namespace bipedd {

// Where the control board is. An empty host: no board configured.
struct BoardAddress {
    std::string host;
    uint16_t port = 4210;   // linkproto::kCmdPort
    bool configured() const { return !host.empty(); }
    std::string str() const { return host + ":" + std::to_string(port); }
};

// What the conf file sets.
struct Conf {
    BoardAddress board;
    bool pi_halt = true;   // the Pi's low-battery halt request (README "The Pi's low-battery halt")
};

// The conf file: lines of "key = value", '#' starts a comment. Keys: board_host (a host name or
// an IPv4 address; empty = none), board_port (1..65535), pi_halt (on or off). An unknown key or a
// bad value is an error (`err` = "<path>:<line>: bad setting: <line>"), and `out` is left as it
// was: a typo must not pass for a setting.
bool parseConf(const std::string& text, const std::string& path, Conf& out, std::string& err);

// Reads /etc/biped.conf, or $BIPED_CONF. A missing /etc/biped.conf is no settings; a missing
// $BIPED_CONF file is an error.
bool readConf(Conf& out, std::string& err);

// "HOST" or "HOST:PORT" (the --board option). False on an empty host, a bad host or a bad port.
bool parseBoard(const std::string& arg, BoardAddress& out);

// A host name or a dotted IPv4 address: letters, digits, '-' and '.', at most 253 characters.
bool validHost(const std::string& host);

// 1..65535, digits only.
bool parsePort(const std::string& s, uint16_t& out);

}  // namespace bipedd
