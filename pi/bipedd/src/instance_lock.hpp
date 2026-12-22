// One bipedd per control board: two commanders on one board would take its beacon from each other
// and interleave their ARM levels (one latch per robot, docs/control-channel.md "Arming over the
// link"). The first bipedd for a board address holds a flock on a lock file named after it; a
// second refuses to start. The kernel drops the lock when the process ends, however it ends, so a
// stale file never blocks a start. (rover-bot's pi/slam/single_owner.hpp is the same idea.)
#pragma once

#include <string>

namespace bipedd {

// The lock file's directory: $RUNTIME_DIRECTORY (systemd's RuntimeDirectory=), else
// $XDG_RUNTIME_DIR, else /tmp.
std::string runtimeDir();

// $RUNTIME_DIRECTORY alone (its first entry), or "" when it is unset or empty: a directory that
// exists only while the service runs (/run/bipedd on the Pi). The halt request is written there and
// nowhere else, so that only the service can raise it and it never outlives the service.
std::string serviceRuntimeDir();

// The halt request's file name in serviceRuntimeDir() (pi/biped-halt.path watches
// /run/bipedd/halt-request).
constexpr const char* kHaltRequestName = "halt-request";

// Writes `line` and a newline to dir/name, whole or not at all: into dir/.name.tmp first, then
// rename(2) over dir/name. False, with the reason in `err`, if any step fails (the temporary file
// is removed again).
bool writeFileAtomic(const std::string& dir, const std::string& name, const std::string& line,
                     std::string& err);

// "bipedd-<host>-<port>.lock", every character but [A-Za-z0-9.-] as '_'.
std::string lockName(const std::string& host, unsigned port);

// "bipedd-serial<path>.lock" for a board on a serial device, with the same substitution
// ("/dev/serial0": "bipedd-serial_dev_serial0.lock").
std::string serialLockName(const std::string& path);

class InstanceLock {
public:
    InstanceLock() = default;
    InstanceLock(const InstanceLock&) = delete;
    InstanceLock& operator=(const InstanceLock&) = delete;
    ~InstanceLock();

    // True when this process now holds `path`. False, with the reason in `err`, when another
    // process does, or the file cannot be opened.
    bool acquire(const std::string& path, std::string& err);

private:
    int fd_ = -1;
};

}  // namespace bipedd
