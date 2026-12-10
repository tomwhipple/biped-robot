// bipedd: the biped's bus adapter. The single commander of the control board's link, and the robot
// on the lab's bus (robo-control docs/interfaces.md sections 1, 2, 3, 5). pi/bipedd/README.md says
// what goes where.
#pragma once

#include <cstdint>
#include <string>

#include "conf.hpp"
#include "flight.hpp"
#include "link_rules.hpp"

namespace bipedd {

struct Options {
    BoardAddress board;                  // not configured(): on the bus, nothing on the link
    uint16_t tlm_port = 4211;            // linkproto::kTlmPort: where the board's beacons arrive
    std::string robot_id = "biped";
    bool simulated = false;
    std::string description_commit;
    int64_t home_timeout_ms = kHomeTimeoutMs;
    int64_t arm_silent_ms = kArmSilentMs;
    bool pi_halt = true;                 // the conf file's pi_halt: raise the low-battery halt request
    int64_t halt_hold_ms = kHaltHoldMs;
    // The board's Wi-Fi CLI, where CLI lines for a board on UDP go (README "The board's command line on the bus").
    uint16_t wcli_port = 4213;           // wcli::kPort
    std::string wcli_key_file;           // the conf file's wcli_key_file; empty = no key, no relay over UDP
    // The board's flight records (README "Flight records on the bus"): the settings, and the plan made from them
    // and the board (planFlight), which run() follows.
    FlightConf flight;
    FlightPlan flight_plan;
};

// Opens the bus from the ROBO_* environment and runs until SIGINT/SIGTERM. Returns the exit code:
// 0 after a signal, 1 when it cannot start (another bipedd commands the board, the beacon port is
// taken, the bus does not open).
int run(const Options& opts);

// "<git describe> (link v<N>)" of the build.
const char* version();

}  // namespace bipedd
