#include "beacon_stream.hpp"

#include <algorithm>
#include <cstring>
#include <utility>

#include "linkproto/leg_pose.h"
#include "linkproto/protocol.h"

namespace bipedd {

namespace {

constexpr size_t kLengths[] = {
    linkproto::kTlmLen,       linkproto::kTlmLenAtt,    linkproto::kTlmLenPwr,
    linkproto::kTlmLenAttPwr, linkproto::kTlmLenExt,    linkproto::kTlmLenExtAtt,
    linkproto::kTlmLenExtPwr, linkproto::kTlmLenExtAttPwr,
};
constexpr size_t kHeadLen = 3;   // magic, version
constexpr uint8_t kHeads[][kHeadLen] = {
    {linkproto::kMagicTlm[0], linkproto::kMagicTlm[1], linkproto::kVersion},
    {linkproto::kMagicLegPose[0], linkproto::kMagicLegPose[1], linkproto::kVersion},
};

// How many of the first bytes of `p` (n of them) match a frame head: 3 = a head; less = a
// prefix of one that the stream ended inside.
size_t headMatch(const uint8_t* p, size_t n) {
    size_t best = 0;
    for (const auto& head : kHeads) {
        size_t k = 0;
        while (k < n && k < kHeadLen && p[k] == head[k]) ++k;
        best = std::max(best, k);
    }
    return best;
}

}  // namespace

void BeaconStream::push(const uint8_t* data, size_t n, int64_t now_ms) {
    if (n == 0) return;
    buf_.insert(buf_.end(), data, data + n);
    last_rx_ms_ = now_ms;
}

void BeaconStream::text(uint8_t b) {
    ++text_bytes_;
    if (b == '\n' || b == '\r') {
        if (!line_.empty()) {
            lines_.emplace_back();
            lines_.back().swap(line_);   // line_ is empty again
        }
        return;
    }
    // Printable ASCII as it is; anything else (boot-ROM noise at another baud rate) as '.'.
    line_.push_back(b >= 0x20 && b < 0x7f ? static_cast<char>(b) : '.');
    if (line_.size() >= kMaxLine) {
        lines_.emplace_back();
        lines_.back().swap(line_);
    }
}

size_t BeaconStream::next(uint8_t* out, int64_t now_ms) {
    for (;;) {
        // Text up to the next frame head, or up to a head's prefix at the very end.
        size_t i = 0;
        while (i < buf_.size()) {
            const size_t m = headMatch(buf_.data() + i, buf_.size() - i);
            if (m == kHeadLen || m == buf_.size() - i) break;
            text(buf_[i]);
            ++i;
        }
        buf_.erase(buf_.begin(), buf_.begin() + static_cast<std::ptrdiff_t>(i));
        const bool settled = now_ms - last_rx_ms_ >= kSettleMs;
        if (buf_.size() < kHeadLen) {
            // Nothing, or a head's prefix: wait for more, unless the stream has gone quiet (a
            // frame's head never stops half-way), when it is text.
            if (settled) {
                for (const uint8_t b : buf_) text(b);
                buf_.clear();
            }
            return 0;
        }

        size_t best = 0;
        for (const size_t len : kLengths) {
            linkproto::Telemetry t;
            if (len <= buf_.size() && linkproto::decodeTelemetry(buf_.data(), len, t) == linkproto::Err::kOk) {
                best = len;
            }
        }
        // The leg odometry's frame has one length.
        const bool leg_pose = buf_[1] == linkproto::kMagicLegPose[1];
        linkproto::LegPose pose;
        if (leg_pose && linkproto::decodeLegPose(buf_.data(), std::min(buf_.size(), linkproto::kLegPoseLen), pose) ==
                            linkproto::Err::kOk) {
            best = linkproto::kLegPoseLen;
        }
        const bool whole = buf_.size() >= (leg_pose ? linkproto::kLegPoseLen : linkproto::kTlmLenMax);
        if (!whole && !settled) return 0;   // a longer frame may still be arriving
        if (best == 0) {
            // Not a frame: its first byte is text, and the search goes on from the next.
            text(buf_[0]);
            buf_.erase(buf_.begin());
            continue;
        }
        std::memcpy(out, buf_.data(), best);
        buf_.erase(buf_.begin(), buf_.begin() + static_cast<std::ptrdiff_t>(best));
        return best;
    }
}

int64_t BeaconStream::deadline() const {
    if (buf_.empty()) return -1;
    return last_rx_ms_ + kSettleMs;
}

std::vector<std::string> BeaconStream::takeLines() {
    std::vector<std::string> out;
    out.swap(lines_);
    return out;
}

}  // namespace bipedd
