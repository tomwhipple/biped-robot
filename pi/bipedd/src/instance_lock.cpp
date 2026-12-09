#include "instance_lock.hpp"

#include <cerrno>
#include <cstdlib>
#include <cstring>

#include <fcntl.h>
#include <sys/file.h>
#include <unistd.h>

namespace bipedd {

namespace {

// The first entry of a ':'-separated directory list in the environment, or "".
std::string firstDir(const char* name) {
    const char* v = std::getenv(name);
    if (v == nullptr) return "";
    std::string dir(v);
    // RuntimeDirectory= with several directories gives a ':'-separated list: the first is ours.
    const size_t colon = dir.find(':');
    if (colon != std::string::npos) dir.resize(colon);
    return dir;
}

}  // namespace

std::string runtimeDir() {
    for (const char* name : {"RUNTIME_DIRECTORY", "XDG_RUNTIME_DIR"}) {
        std::string dir = firstDir(name);
        if (!dir.empty()) return dir;
    }
    return "/tmp";
}

std::string serviceRuntimeDir() { return firstDir("RUNTIME_DIRECTORY"); }

bool writeFileAtomic(const std::string& dir, const std::string& name, const std::string& line,
                     std::string& err) {
    const std::string path = dir + "/" + name;
    const std::string tmp = dir + "/." + name + ".tmp";
    const int fd = ::open(tmp.c_str(), O_WRONLY | O_CREAT | O_TRUNC | O_CLOEXEC, 0644);
    if (fd < 0) {
        err = "cannot create " + tmp + ": " + std::strerror(errno);
        return false;
    }
    const std::string text = line + "\n";
    size_t done = 0;
    bool ok = true;
    while (done < text.size()) {
        const ssize_t n = ::write(fd, text.data() + done, text.size() - done);
        if (n < 0 && errno == EINTR) continue;
        if (n <= 0) {
            ok = false;
            break;
        }
        done += static_cast<size_t>(n);
    }
    if (!ok || ::fsync(fd) != 0) {
        err = "cannot write " + tmp + ": " + std::strerror(errno);
        ::close(fd);
        ::unlink(tmp.c_str());
        return false;
    }
    if (::close(fd) != 0 || ::rename(tmp.c_str(), path.c_str()) != 0) {
        err = "cannot put " + path + " in place: " + std::strerror(errno);
        ::unlink(tmp.c_str());
        return false;
    }
    return true;
}

namespace {

std::string sanitized(std::string out) {
    for (char& c : out) {
        const bool ok = (c >= 'a' && c <= 'z') || (c >= 'A' && c <= 'Z') || (c >= '0' && c <= '9') ||
                        c == '.' || c == '-';
        if (!ok) c = '_';
    }
    return out;
}

}  // namespace

std::string lockName(const std::string& host, unsigned port) {
    return sanitized("bipedd-" + host + "-" + std::to_string(port) + ".lock");
}

std::string serialLockName(const std::string& path) { return sanitized("bipedd-serial" + path + ".lock"); }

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
