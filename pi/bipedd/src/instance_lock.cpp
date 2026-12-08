#include "instance_lock.hpp"

#include <cerrno>
#include <cstdlib>
#include <cstring>

#include <fcntl.h>
#include <sys/file.h>
#include <unistd.h>

namespace bipedd {

std::string runtimeDir() {
    for (const char* name : {"RUNTIME_DIRECTORY", "XDG_RUNTIME_DIR"}) {
        const char* v = std::getenv(name);
        if (v == nullptr || *v == '\0') continue;
        std::string dir(v);
        // RuntimeDirectory= with several directories gives a ':'-separated list: the first is ours.
        const size_t colon = dir.find(':');
        if (colon != std::string::npos) dir.resize(colon);
        if (!dir.empty()) return dir;
    }
    return "/tmp";
}

std::string lockName(const std::string& host, unsigned port) {
    std::string out = "bipedd-" + host + "-" + std::to_string(port) + ".lock";
    for (char& c : out) {
        const bool ok = (c >= 'a' && c <= 'z') || (c >= 'A' && c <= 'Z') || (c >= '0' && c <= '9') ||
                        c == '.' || c == '-';
        if (!ok) c = '_';
    }
    return out;
}

InstanceLock::~InstanceLock() {
    if (fd_ >= 0) ::close(fd_);
}

bool InstanceLock::acquire(const std::string& path, std::string& err) {
    const int fd = ::open(path.c_str(), O_RDWR | O_CREAT | O_CLOEXEC, 0644);
    if (fd < 0) {
        err = "cannot open " + path + ": " + std::strerror(errno);
        return false;
    }
    if (::flock(fd, LOCK_EX | LOCK_NB) != 0) {
        err = errno == EWOULDBLOCK
                  ? "another bipedd already commands this board (it holds " + path + ")"
                  : "cannot lock " + path + ": " + std::strerror(errno);
        ::close(fd);
        return false;
    }
    fd_ = fd;
    return true;
}

}  // namespace bipedd
