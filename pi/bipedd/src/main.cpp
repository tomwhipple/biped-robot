#include <cstdio>
#include <cstdlib>
#include <string>

#include "bipedd.hpp"
#include "conf.hpp"

namespace {

void usage(FILE* out) {
    std::fprintf(out,
                 "usage: bipedd [--board HOST[:PORT] | --board-uart DEVICE] [--tlm-port N] [--wcli-port N]\n"
                 "              [--flight-port N|off] [--flight-bind ADDR] [--flight-from ADDR] [--robot-id ID]\n"
                 "              [--simulated] [--description-commit HASH]\n"
                 "       bipedd --version\n"
                 "The control board is a host on the network (--board, else board_host and board_port in\n"
                 "/etc/biped.conf or the file $BIPED_CONF names; the command port defaults to 4210), or a\n"
                 "serial device wired to its UART0 (--board-uart, else board_uart in the file, e.g.\n"
                 "/dev/serial0, at 115200 baud). Either option overrides the file's board.\n"
                 "With no address bipedd is on the bus (State NO_LINK, Event NO_BOARD) and sends nothing.\n"
                 "The battery guard at LANDING or SAFE for 5 s raises the Pi's halt request\n"
                 "($RUNTIME_DIRECTORY/halt-request, Event PI_HALT); pi_halt = off in the file turns it off.\n"
                 "--tlm-port is the local UDP port the board's beacons arrive on (default 4211, the\n"
                 "firmware's). --wcli-port is the board's Wi-Fi CLI port (default 4213), where CLI lines\n"
                 "from the bus go for a board on UDP, with the key wcli_key_file in the file names.\n"
                 "--flight-port is the UDP port the board's flight records arrive on (default 4220, off: none;\n"
                 "flight_port in the file), each published raw on robot/<id>/flight. --flight-bind is the IPv4\n"
                 "address listened on (flight_bind; default every address, 127.0.0.1 for a loopback board).\n"
                 "Records are taken from --flight-from (flight_from) when set, else from the board's address\n"
                 "(--board), else, with the board on the UART, from any sender, each new one announced.\n"
                 "Bus settings come from ROBO_NS, ROBO_ZENOH_MODE, ROBO_ZENOH_LISTEN,\n"
                 "ROBO_ZENOH_CONNECT and ROBO_ZENOH_SCOUTING. Without ROBO_ZENOH_LISTEN it listens on\n"
                 "tcp/[::]:7447 (a free port if that one is taken).\n");
}

}  // namespace

int main(int argc, char** argv) {
    bipedd::Options opts;
    bool board_given = false;
    bool uart_given = false;
    // The flight settings given on the command line, each over the conf file's.
    std::string flight_port_arg, flight_bind_arg, flight_from_arg;
    bipedd::FlightConf flight_cli;
    for (int i = 1; i < argc; ++i) {
        const std::string a = argv[i];
        auto value = [&](const char* name) -> const char* {
            if (i + 1 >= argc) {
                std::fprintf(stderr, "bipedd: %s needs a value\n", name);
                return nullptr;
            }
            return argv[++i];
        };
        if (a == "--version") {
            std::printf("bipedd %s\n", bipedd::version());
            return 0;
        } else if (a == "-h" || a == "--help") {
            usage(stdout);
            return 0;
        } else if (a == "--simulated") {
            opts.simulated = true;
        } else if (a == "--flight-port" || a == "--flight-bind" || a == "--flight-from") {
            const char* v = value(a.c_str());
            if (v == nullptr) return 2;
            const std::string s = v;
            if (a == "--flight-port" ? !bipedd::parseFlightPort(s, flight_cli) : !bipedd::validIpv4(s)) {
                std::fprintf(stderr, "bipedd: %s wants %s, got '%s'\n", a.c_str(),
                             a == "--flight-port" ? "1..65535 or off" : "an IPv4 address", v);
                return 2;
            }
            (a == "--flight-port" ? flight_port_arg : a == "--flight-bind" ? flight_bind_arg : flight_from_arg) = s;
        } else if (a == "--board" || a == "--board-uart" || a == "--tlm-port" || a == "--wcli-port" || a == "--robot-id" ||
                   a == "--description-commit" ||
                   a == "--home-timeout-ms" || a == "--arm-silent-ms" || a == "--halt-hold-ms") {
            const char* v = value(a.c_str());
            if (v == nullptr) return 2;
            const std::string s = v;
            if (a == "--board") {
                if (!bipedd::parseBoard(s, opts.board)) {
                    std::fprintf(stderr, "bipedd: --board wants HOST or HOST:PORT, got '%s'\n", v);
                    return 2;
                }
                board_given = true;
            } else if (a == "--board-uart") {
                if (!bipedd::validUartPath(s)) {
                    std::fprintf(stderr, "bipedd: --board-uart wants a device's absolute path, got '%s'\n", v);
                    return 2;
                }
                opts.board.uart = s;
                uart_given = true;
            } else if (a == "--tlm-port") {
                if (!bipedd::parsePort(s, opts.tlm_port)) {
                    std::fprintf(stderr, "bipedd: --tlm-port wants 1..65535, got '%s'\n", v);
                    return 2;
                }
            } else if (a == "--wcli-port") {
                if (!bipedd::parsePort(s, opts.wcli_port)) {
                    std::fprintf(stderr, "bipedd: --wcli-port wants 1..65535, got '%s'\n", v);
                    return 2;
                }
            } else if (a == "--robot-id") {
                opts.robot_id = s;
            } else if (a == "--description-commit") {
                opts.description_commit = s;
            } else {
                // For tests: the home's time limit (default 20000), the arm-silence time (default
                // 10000) and the low-battery halt's hold time (default 5000), 1000..600000 ms.
                char* end = nullptr;
                const long ms = std::strtol(v, &end, 10);
                if (*end != '\0' || ms < 1000 || ms > 600000) {
                    std::fprintf(stderr, "bipedd: %s wants 1000..600000, got '%s'\n", a.c_str(), v);
                    return 2;
                }
                (a == "--home-timeout-ms"  ? opts.home_timeout_ms
                 : a == "--arm-silent-ms" ? opts.arm_silent_ms
                                          : opts.halt_hold_ms) = ms;
            }
        } else {
            std::fprintf(stderr, "bipedd: unknown argument '%s'\n", a.c_str());
            usage(stderr);
            return 2;
        }
    }
    if (board_given && uart_given) {
        std::fprintf(stderr, "bipedd: --board and --board-uart: one link only\n");
        return 2;
    }
    if (opts.robot_id.empty() || opts.robot_id.find_first_of("/*$?#") != std::string::npos) {
        std::fprintf(stderr, "bipedd: bad --robot-id '%s'\n", opts.robot_id.c_str());
        return 2;
    }
    // Settings the service reads at start: /etc/biped.conf, or the file $BIPED_CONF names. A bad
    // file stops the start even when --board is given: a typo must not wait for the day the
    // command line changes.
    bipedd::Conf conf;
    std::string err;
    if (!bipedd::readConf(conf, err)) {
        std::fprintf(stderr, "bipedd: %s\n", err.c_str());
        return 1;
    }
    if (!board_given && !uart_given) opts.board = conf.board;
    opts.pi_halt = conf.pi_halt;
    opts.wcli_key_file = conf.wcli_key_file;
    opts.flight = conf.flight;
    if (!flight_port_arg.empty()) {
        opts.flight.on = flight_cli.on;
        if (flight_cli.on) opts.flight.port = flight_cli.port;
    }
    if (!flight_bind_arg.empty()) opts.flight.bind = flight_bind_arg;
    if (!flight_from_arg.empty()) opts.flight.from = flight_from_arg;
    opts.flight_plan = bipedd::planFlight(opts.board, opts.flight);
    return bipedd::run(opts);
}
