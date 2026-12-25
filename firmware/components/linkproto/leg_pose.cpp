#include "linkproto/leg_pose.h"

namespace linkproto {
namespace {

// protocol.py's _micro(): round-half-even (nearbyint) into int32, saturated.
int32_t micro(float v) {
    const double u = nearbyint(static_cast<double>(v) * 1e6);
    if (u <= -2147483648.0) return INT32_MIN;
    if (u >= 2147483647.0) return INT32_MAX;
    return static_cast<int32_t>(u);
}

float fromMicro(uint64_t raw) {
    return static_cast<float>(static_cast<double>(static_cast<int32_t>(static_cast<uint32_t>(raw))) * 1e-6);
}

// Little-endian, n bytes.
void put(uint8_t* p, uint64_t v, size_t n) {
    for (size_t i = 0; i < n; ++i) p[i] = static_cast<uint8_t>((v >> (8 * i)) & 0xFFu);
}

uint64_t get(const uint8_t* p, size_t n) {
    uint64_t v = 0;
    for (size_t i = 0; i < n; ++i) v |= static_cast<uint64_t>(p[i]) << (8 * i);
    return v;
}

}  // namespace

size_t encodeLegPose(uint8_t* out, const LegPose& p) {
    const bool valid = p.valid && isfinite(p.x) && isfinite(p.y) && isfinite(p.yaw);
    out[0] = kMagicLegPose[0];
    out[1] = kMagicLegPose[1];
    out[2] = kVersion;
    out[3] = valid ? kLegPoseValid : uint8_t{0};
    put(out + 4, p.epoch, 4);
    put(out + 8, valid ? p.t_us : 0, 8);
    put(out + 16, valid ? p.age_ms : kLegPoseAgeMax, 2);
    put(out + 18, valid ? static_cast<uint32_t>(micro(p.x)) : 0, 4);
    put(out + 22, valid ? static_cast<uint32_t>(micro(p.y)) : 0, 4);
    put(out + 26, valid ? static_cast<uint32_t>(micro(p.yaw)) : 0, 4);
    put(out + 30, crc16Ccitt(out, 30), 2);
    return kLegPoseLen;
}

Err decodeLegPose(const uint8_t* buf, size_t len, LegPose& out) {
    if (len != kLegPoseLen) return Err::kBadLength;
    if (buf[0] != kMagicLegPose[0] || buf[1] != kMagicLegPose[1]) return Err::kBadMagic;
    if (buf[2] != kVersion) return Err::kBadVersion;
    if (get(buf + 30, 2) != crc16Ccitt(buf, 30)) return Err::kBadCrc;
    out = LegPose{};
    out.epoch = static_cast<uint32_t>(get(buf + 4, 4));
    if ((buf[3] & kLegPoseValid) == 0) return Err::kOk;
    out.valid = true;
    out.t_us = get(buf + 8, 8);
    out.age_ms = static_cast<uint16_t>(get(buf + 16, 2));
    out.x = fromMicro(get(buf + 18, 4));
    out.y = fromMicro(get(buf + 22, 4));
    out.yaw = fromMicro(get(buf + 26, 4));
    return Err::kOk;
}

}  // namespace linkproto
