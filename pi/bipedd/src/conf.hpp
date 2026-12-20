// bipedd's settings: the command line and /etc/biped.conf (or the file $BIPED_CONF names).
// Pure: parsing takes text and returns an error string, so tests/test_units.cpp drives it.
#pragma once

#include <cstddef>
#include <cstdint>
#include <string>

namespace bipedd {

// Where the control board is: a host on the network (UDP), or a serial device (the Pi's header
// UART, issue #395). Neither: no board configured. Never both.
struct BoardAddress {
    std::string host;
    uint16_t port = 4210;   // linkproto::kCmdPort
    std::string uart;       // a serial device's path, e.g. /dev/serial0
    bool configured() const { return !host.empty() || !uart.empty(); }
    bool serial() const { return !uart.empty(); }
    std::string str() const { return serial() ? uart : host + ":" + std::to_string(port); }
};

// Where the board's flight records (UDP datagrams, firmware/main/flight_rec.h) are taken from: README "Flight
// records on the bus".
struct FlightConf {
    bool on = true;          // flight_port = off: no listener
    uint16_t port = 4220;    // flightrec::kDefaultPort
    std::string bind;        // an IPv4 address to listen on; empty = 127.0.0.1 for a loopback board, else every address
    std::string from;        // an IPv4 address whose records alone are taken; empty = the board's (UDP), anyone's (UART)
};

// What the conf file sets.
struct Conf {
    BoardAddress board;
    FlightConf flight;
    bool pi_halt = true;   // the Pi's low-battery halt request (README "The Pi's low-battery halt")
    std::string wcli_key_file;   // the board's Wi-Fi CLI key, for CLI lines to a board on UDP; empty = none
};

// The Wi-Fi CLI's shared key (firmware/components/wcli: wcli::kKeyLen).
constexpr size_t kWcliKeyLen = 32;

// The key from `path`: 64 hex digits (white space ignored), in a file only its owner can read or write (ssh's
// rule, link/wcliproto.py load_key). False, with the reason in `err` (never the key), otherwise.
bool readKeyFile(const std::string& path, uint8_t key[kWcliKeyLen], std::string& err);

// The conf file: lines of "key = value", '#' starts a comment. Keys: board_host (a host name or
// an IPv4 address; empty = none), board_port (1..65535), board_uart (a serial device's absolute
// path; empty = none), pi_halt (on or off), wcli_key_file (an absolute path; empty = none), flight_port (1..65535 or
// off), flight_bind and flight_from (a dotted IPv4 address; empty = the default). An unknown key or a bad value is an
// error (`err` =
// "<path>:<line>: bad setting: <line>"), and so are board_host and board_uart both set (`err` =
// "<path>: board_host and board_uart are both set: one link only"); `out` is then left as it was:
// a typo must not pass for a setting.
bool parseConf(const std::string& text, const std::string& path, Conf& out, std::string& err);

// Reads /etc/biped.conf, or $BIPED_CONF. A missing /etc/biped.conf is no settings; a missing
// $BIPED_CONF file is an error.
bool readConf(Conf& out, std::string& err);

// "HOST" or "HOST:PORT" (the --board option). False on an empty host, a bad host or a bad port.
bool parseBoard(const std::string& arg, BoardAddress& out);

// An absolute path of letters, digits, '/', '_', '-' and '.', at most 255 characters, with no ".."
// and no "//", not ending in '/': a serial device (/dev/serial0, /dev/ttyAMA0).
bool validUartPath(const std::string& path);

// A host name or a dotted IPv4 address: letters, digits, '-' and '.', at most 253 characters.
bool validHost(const std::string& host);

// 1..65535, digits only.
bool parsePort(const std::string& s, uint16_t& out);

// A dotted IPv4 address (four decimal parts 0..255), no name.
bool validIpv4(const std::string& s);

// flight_port's value (and --flight-port's): "off", or 1..65535 (the listener on). False on anything else.
bool parseFlightPort(const std::string& s, FlightConf& out);

}  // namespace bipedd
