// The words after `run` (cli.cpp cmdRun): `run [force] [stub force]`. Each force skips one check and holds for
// that arm only. Pure: host-tested in test_fallguard.
#pragma once
#include <string.h>

namespace robot {

struct RunArgs {
    bool ok = false;      // false: a word it does not know, and nothing is armed. A mistyped force must not arm
    bool force = false;   // `force`: skip the check that the calibration fits the body
    bool stub = false;    // `stub force`: arm on the IMU stub (imu::armCheck)
};

inline RunArgs parseRun(int argc, const char* const* argv) {
    RunArgs r;
    int i = 1;
    r.force = i < argc && !strcmp(argv[i], "force");
    if (r.force) ++i;
    r.stub = i + 1 < argc && !strcmp(argv[i], "stub") && !strcmp(argv[i + 1], "force");
    if (r.stub) i += 2;
    r.ok = i >= argc;
    return r;
}

}  // namespace robot
