#include "wcli_client.hpp"

#include <algorithm>
#include <cstring>

namespace bipedd {

namespace {

uint64_t le64(const uint8_t* p) {
    uint64_t v = 0;
    for (int i = 7; i >= 0; --i) v = (v << 8) | p[i];
    return v;
}

uint32_t le32(const uint8_t* p) {
    return static_cast<uint32_t>(p[0]) | (static_cast<uint32_t>(p[1]) << 8) | (static_cast<uint32_t>(p[2]) << 16) |
           (static_cast<uint32_t>(p[3]) << 24);
}

}  // namespace

WcliClient::WcliClient(const uint8_t key[wcli::kKeyLen]) { wcli::deriveKeys(key, keys_); }

void WcliClient::send(Io& io, wcli::Type type, uint32_t seq, uint32_t aux, uint16_t flags,
                      const std::string& payload, const uint64_t* sid) {
    wcli::Msg m;
    m.type = type;
    m.sid = sid != nullptr ? *sid : sid_;
    m.seq = seq;
    m.aux = aux;
    m.flags = flags;
    m.len = static_cast<uint16_t>(payload.size());
    m.payload = reinterpret_cast<const uint8_t*>(payload.data());
    std::vector<uint8_t> out(wcli::kMaxDatagram);
    const size_t n = wcli::encode(out.data(), out.size(), m, keys_.c2r);
    if (n == 0) return;   // too long: the caller never asks (lines are at most kMaxLine)
    out.resize(n);
    io.send.push_back(std::move(out));
}

void WcliClient::poll(int64_t now, Io& io, bool resend) {
    last_poll_ = now;
    delivered_since_ack_ = 0;
    send(io, wcli::Type::kPoll, 0, out_next_, resend ? wcli::kPollResend : uint16_t{0});
}

void WcliClient::resetSession() {
    phase_ = Phase::kIdle;
    sid_ = 0;
    cmd_seq_ = 0;
    out_next_ = robot_out_next_ = 1;
    buffer_.clear();
    status_ = Status{};
    gap_since_ = -1;
    delivered_since_ack_ = 0;
    cur_ = Cur{};
    sent_.clear();
}

void WcliClient::startHello(int64_t now, uint64_t nonce, Io& io) {
    resetSession();
    phase_ = Phase::kHello;
    phase_t0_ = now;
    hello_nonce_ = nonce != 0 ? nonce : 1;
    last_tx_ = now;
    send(io, wcli::Type::kHello, 0, 0, 0, "", &hello_nonce_);
}

void WcliClient::failQueue(const std::string& code, const std::string& why, Io& io) {
    for (const Line& l : queue_) io.notes.push_back({code, l, why});
    queue_.clear();
}

bool WcliClient::submit(const Line& line, int64_t now, uint64_t nonce, Io& io) {
    if (waiting() > kMaxQueue) return false;
    queue_.push_back(line);
    last_activity_ = now;
    if (phase_ == Phase::kIdle) {
        startHello(now, nonce, io);
    } else if (phase_ == Phase::kReady && !cur_.on) {
        startNext(now, io);
    }
    return true;
}

void WcliClient::startNext(int64_t now, Io& io) {
    if (cur_.on || queue_.empty()) return;
    cur_ = Cur{};
    cur_.on = true;
    cur_.line = queue_.front();
    queue_.pop_front();
    cur_.seq = ++cmd_seq_;
    sent_[cur_.seq] = cur_.line;
    if (sent_.size() > kMaxQueue + 1) sent_.erase(sent_.begin());
    tag_ = cur_.line;
    cur_.t0 = cur_.last_tx = cur_.progress = now;
    status_ = Status{};
    send(io, wcli::Type::kCmd, cur_.seq, 0, 0, cur_.line.text);
}

void WcliClient::finish(int64_t now) {
    cur_ = Cur{};
    last_activity_ = now;
}

void WcliClient::onDatagram(const uint8_t* buf, size_t n, int64_t now, Io& io) {
    wcli::Msg m;
    if (wcli::decode(buf, n, keys_.r2c, m) != wcli::Err::kOk) {
        ++bad_;   // forged, corrupt, or not for this key: dropped
        return;
    }
    if (m.type == wcli::Type::kChallenge) {
        if (phase_ == Phase::kHello && m.len == 8 && le64(m.payload) == hello_nonce_ && m.sid != 0) {
            sid_ = m.sid;
            phase_ = Phase::kPair;
            last_tx_ = now;
            poll(now, io);
        }
        return;
    }
    if (sid_ == 0 || m.sid != sid_) return;   // another session's, or none yet
    if (m.type == wcli::Type::kStale) {
        // The board rebooted or another client paired: whatever was in flight may or may not have run, and is
        // never sent again into a new session (the reference client's "unknown").
        if (cur_.on) {
            io.notes.push_back({"CLI_LOST", cur_.line, "the board's Wi-Fi CLI session ended (the board restarted, or "
                                                       "another client paired): it may or may not have run"});
        }
        flushPartial(io);
        const bool more = !queue_.empty();
        resetSession();
        if (more) {
            // The lines still waiting go into a fresh session: the next tick() says HELLO with a fresh nonce.
            phase_ = Phase::kHello;
            phase_t0_ = now;
            hello_nonce_ = 0;
            last_tx_ = now - 2 * kRetryMs;
        }
        return;
    }
    if (m.type == wcli::Type::kStatus) {
        const bool unpaired_busy = (m.flags & wcli::kStBusy) != 0 && m.seq == 0 && m.aux == 0 && m.len == 0;
        if (phase_ == Phase::kPair) {
            if (unpaired_busy) return;   // busy, not paired yet: the pairing POLL is re-sent
            out_next_ = robot_out_next_ = m.seq;   // output from before the session is not ours
            cmd_seq_ = m.aux;
            phase_ = Phase::kReady;
            last_activity_ = now;
            startNext(now, io);
            return;
        }
        if (phase_ != Phase::kReady || unpaired_busy) return;
        status_ = Status{true, m.seq, m.aux, m.len >= 4 ? le32(m.payload) : 1, m.flags};
        robot_out_next_ = std::max(robot_out_next_, m.seq);
        if (status_.oldest > out_next_) {
            const uint32_t lost = status_.oldest - out_next_;
            lost_ += lost;
            text("[wcli: " + std::to_string(lost) + " chunk(s) of robot output lost]\r\n", io);
            out_next_ = status_.oldest;
            deliver(now, io);
        }
        noteGap(now);
        progress(now, 0, io);
        return;
    }
    if (m.type == wcli::Type::kOut && phase_ == Phase::kReady) {
        if (m.seq < out_next_ || buffer_.count(m.seq) != 0) return;   // a duplicate
        Chunk c;
        c.cmd = m.aux;
        c.flags = m.flags;
        c.text.assign(reinterpret_cast<const char*>(m.payload), m.len);
        buffer_[m.seq] = std::move(c);
        robot_out_next_ = std::max(robot_out_next_, m.seq + 1);
        deliver(now, io);
        noteGap(now);
        progress(now, 0, io);
    }
}

void WcliClient::deliver(int64_t now, Io& io) {
    for (auto it = buffer_.find(out_next_); it != buffer_.end(); it = buffer_.find(out_next_)) {
        const Chunk c = std::move(it->second);
        buffer_.erase(it);
        ++out_next_;
        ++delivered_since_ack_;
        const auto f = sent_.find(c.cmd);
        if (f != sent_.end() && (f->second.controller_id != tag_.controller_id ||
                                 f->second.line_seq != tag_.line_seq)) {
            flushPartial(io);   // what came before is the other line's
            tag_ = f->second;
        }
        text(c.text, io);
        if (cur_.on && c.cmd == cur_.seq && (c.flags & wcli::kOutAsync) == 0) {
            cur_.progress = now;
            if ((c.flags & wcli::kOutDone) != 0) {
                cur_.done = true;
                cur_.refused = (c.flags & wcli::kOutRefused) != 0;
            }
        }
    }
}

void WcliClient::text(const std::string& s, Io& io) {
    for (const char ch : s) {
        if (ch == '\n') {
            if (!partial_.empty() && partial_.back() == '\r') partial_.pop_back();
            io.lines.push_back({partial_, tag_});
            partial_.clear();
            continue;
        }
        partial_ += ch;
        if (partial_.size() >= kMaxPartial) {
            io.lines.push_back({partial_, tag_});
            partial_.clear();
        }
    }
}

void WcliClient::flushPartial(Io& io) {
    if (!partial_.empty() && partial_.back() == '\r') partial_.pop_back();
    if (!partial_.empty()) io.lines.push_back({partial_, tag_});
    partial_.clear();
}

void WcliClient::noteGap(int64_t now) {
    if (out_next_ < robot_out_next_) {
        if (gap_since_ < 0) gap_since_ = now;
    } else {
        gap_since_ = -1;
    }
}

void WcliClient::tick(int64_t now, uint64_t nonce, Io& io) { progress(now, nonce, io); }

void WcliClient::progress(int64_t now, uint64_t nonce, Io& io) {
    switch (phase_) {
        case Phase::kIdle:
            return;
        case Phase::kHello:
        case Phase::kPair:
            if (now - phase_t0_ >= kSessionMs) {
                failQueue("CLI_DENIED",
                          "no Wi-Fi CLI session with the board (off the network, no key provisioned on it, or a "
                          "different key)",
                          io);
                resetSession();
                return;
            }
            if (phase_ == Phase::kHello && nonce != 0 && now - last_tx_ >= 2 * kRetryMs) {
                hello_nonce_ = nonce;
                last_tx_ = now;
                send(io, wcli::Type::kHello, 0, 0, 0, "", &hello_nonce_);
            } else if (phase_ == Phase::kPair && now - last_tx_ >= kRetryMs) {
                last_tx_ = now;
                poll(now, io);
            }
            return;
        case Phase::kReady:
            break;
    }

    if (cur_.on && cur_.step == Step::kAccept) {
        const auto state = static_cast<uint16_t>(status_.flags & wcli::kStStateMask);
        bool accepted = cur_.done;
        if (status_.have && status_.aux == cur_.seq &&
            (state == static_cast<uint16_t>(wcli::CmdState::kQueued) ||
             state == static_cast<uint16_t>(wcli::CmdState::kRunning) ||
             state == static_cast<uint16_t>(wcli::CmdState::kDone))) {
            accepted = true;
        } else if (status_.have && status_.aux < cur_.seq && (status_.flags & wcli::kStBusy) != 0) {
            cur_.busy_seen = true;
            status_ = Status{};
        }
        if (accepted) {
            cur_.step = Step::kCollect;
            cur_.progress = now;
        } else if (now - cur_.t0 >= kAcceptMs) {
            // Not taken in time: CANCEL burns the seq, and the board's answer says whether it ran.
            cur_.step = Step::kCancel;
            cur_.t0 = cur_.last_tx = now;
            status_ = Status{};
            send(io, wcli::Type::kCancel, cur_.seq);
        } else if (now - cur_.last_tx >= kRetryMs) {
            cur_.last_tx = now;
            send(io, wcli::Type::kCmd, cur_.seq, 0, 0, cur_.line.text);
        }
    }
    if (cur_.on && cur_.step == Step::kCancel) {
        const auto state = static_cast<uint16_t>(status_.flags & wcli::kStStateMask);
        if (status_.have && status_.aux >= cur_.seq) {
            if (status_.aux > cur_.seq || state == static_cast<uint16_t>(wcli::CmdState::kCancelled)) {
                io.notes.push_back({"CLI_DENIED", cur_.line,
                                    cur_.busy_seen ? "the board's Wi-Fi CLI was busy: not run"
                                                   : "the board's Wi-Fi CLI did not take it: not run"});
                finish(now);
            } else {
                cur_.step = Step::kCollect;   // it got in after all: collect its output
                cur_.progress = now;
            }
        } else if (now - cur_.t0 >= kCancelMs) {
            io.notes.push_back({"CLI_LOST", cur_.line,
                                "the board's Wi-Fi CLI stopped answering: it may or may not have run"});
            failQueue("CLI_DENIED", "the board's Wi-Fi CLI stopped answering: not sent", io);
            flushPartial(io);
            resetSession();
            return;
        } else if (now - cur_.last_tx >= kRetryMs) {
            cur_.last_tx = now;
            send(io, wcli::Type::kCancel, cur_.seq);
        }
    }
    if (cur_.on && cur_.step == Step::kCollect) {
        if (cur_.done) {
            flushPartial(io);
            if (cur_.refused) {
                io.notes.push_back({"CLI_DENIED", cur_.line,
                                    "the board refused it over Wi-Fi (its reason is on cli/out): not run"});
            }
            poll(now, io);   // ACK the output now, so the board's window is clear
            finish(now);
        } else if (now - cur_.progress >= kIdleOutMs) {
            io.notes.push_back({"CLI_LOST", cur_.line,
                                "no output from it for " + std::to_string(kIdleOutMs) + " ms: it may still be running"});
            finish(now);
        } else if (now - last_poll_ >= kPollMs) {
            poll(now, io, gap_since_ >= 0);
        }
    }
    if (!cur_.on && !queue_.empty()) startNext(now, io);

    if (gap_since_ >= 0 && now - gap_since_ > kResendAfterMs && now - last_resend_ > kResendAfterMs) {
        last_resend_ = now;
        poll(now, io, true);
    } else if (delivered_since_ack_ >= 8 || (delivered_since_ack_ > 0 && now - last_poll_ > 50)) {
        poll(now, io);
    }
    if (!cur_.on) {
        if (now - last_activity_ >= kListenMs) {
            flushPartial(io);
            resetSession();   // let the session go; the next line starts a fresh one
        } else if (now - last_poll_ >= kKeepaliveMs) {
            poll(now, io);
        }
    }
}

}  // namespace bipedd
