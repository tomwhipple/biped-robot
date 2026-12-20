// See include/benchloop/benchloop.h.
#include "benchloop/benchloop.h"

namespace benchloop {

void HeldReply::flush(Sink to) {
    if (len_ == 0) return;
    to(buf_);
    len_ = 0;
    buf_[0] = 0;
}

void HeldReply::write(const char* s, bool hold) {
    if (real_ == nullptr || s == nullptr) return;
    if (hold) held_line_ = true;
    if (!hold || buf_ == nullptr || cap_ < 2) {
        if (hold) {
            // No buffer: out now, under the lock, the no-wait way (counted).
            ++sent_locked_;
            quick()(s);
            return;
        }
        // Idle: straight out, after anything held, so the order is kept.
        if (buf_ != nullptr) flush(held_line_ ? quick() : real_);
        real_(s);
        return;
    }
    const size_t n = strlen(s);
    if (n == 0) return;
    if (len_ + n + 1 > cap_) {
        // It does not fit: what is held goes now, under the lock (counted).
        flush(quick());
        ++sent_locked_;
        if (n + 1 > cap_) {
            quick()(s);
            return;
        }
    }
    memcpy(buf_ + len_, s, n + 1);
    len_ += n;
    ++held_;
}

void HeldReply::end() {
    if (real_ != nullptr && buf_ != nullptr) flush(held_line_ ? quick() : real_);
    real_ = nullptr;
    nowait_ = nullptr;
}

}  // namespace benchloop
