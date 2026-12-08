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

// "bipedd-<host>-<port>.lock", every character but [A-Za-z0-9.-] as '_'.
std::string lockName(const std::string& host, unsigned port);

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
