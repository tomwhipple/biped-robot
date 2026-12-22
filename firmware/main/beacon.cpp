// The telemetry beacon of a link channel. See beacon.h.
#include "beacon.h"

#include <string.h>

#include "linkproto/protocol.h"
#include "power_rail.h"
#include "shared.h"
#include "timesync.h"

namespace robot {

size_t Beacon::build(uint8_t* wire, const Ask& ask, int64_t now_us, bool& joints) {
    linkproto::Telemetry t{};
    t.seq_echo = g_telemetry.seq_echo.load();
    t.state = static_cast<linkproto::LinkState>(g_telemetry.state.load());
    // While benched, ctrl neither runs the watchdog nor publishes, so the
    // snapshot is stale (boot default reads as LIVE). The CLI owns the bus and
    // the link commands nothing: say BENCH, so the client knows an ARM edge
    // (not a walk command) is what it needs to send.
    if (g_mode_request.load() == Mode::kBench) {
        t.state = linkproto::LinkState::kBench;
        // ... and say WHY it is still benched. seq_echo is "the last command
        // seq the loop applied"; benched it applied none, so this is the one
        // state where the field has nothing to lose, which is exactly why the
        // diagnostic rides there (protocol.h kDiag*, docs/control-channel.md).
        // A commander that predates this still decodes the frame: no version,
        // no length change.
        t.seq_echo = linkproto::packDiag(
            false, g_cal_from_nvs.load(),
            static_cast<linkproto::ArmResult>(g_arm_result.load()));
    }
    t.vbat_v = g_telemetry.vbat_mv.load() / 1000.0f;
    t.up_z = g_telemetry.up_z.load();
    t.vx_est = g_telemetry.vx_est.load();
    t.wz_est = g_telemetry.wz_est.load();
    // Bit b = bus joint b (servo kBusServoId[b]).
    t.servo_err = g_telemetry.servo_err.load();
    t.loop_late_pct = g_telemetry.loop_late_pct.load();
    // The wall-clock stamp (timesync.h): the assembly instant, or 0 while
    // SNTP has not answered yet. A pose frame below replaces it with the
    // instant the joints were read.
    t.t_us = timeNowUs();
    // The optional blocks, REQUESTED only. Everything before this line is the
    // classic body byte for byte; a commander that never asks gets exactly
    // the 31 B classic frame.
    if (ask.att) {
        // Unlike the pose block there is no freshness gate: up_x/up_y come
        // from the same publish() as up_z, which the base frame has always
        // carried unconditionally. Gating them differently from the field
        // beside them would be the surprise.
        t.have_att = 1;
        t.up_x = g_telemetry.up_x.load();
        t.up_y = g_telemetry.up_y.load();
    }
    {
        const uint32_t pr = g_pack_reads.load();
        if (pr != pack_reads_seen_) {
            pack_reads_seen_ = pr;
            pack_moved_us_ = now_us;
        }
    }
    if (ask.pwr) {
        // The battery (issue #109): the INA219's pack voltage, which the base
        // frame's vbat (register 62, 0 with the servos off) is not,
        // battguard's level, and power lite's pins.
        t.have_pwr = 1;
        t.pack_mv = now_us - pack_moved_us_ <= 1000 * 1000 ? g_pack_mv.load()
                                                          : uint16_t{0};
        t.batt = static_cast<uint8_t>(battGuard().level());
        uint8_t f = g_pack_guarding.load() ? linkproto::kPwrGuardPack : uint8_t{0};
        if constexpr (rail::kFitted) {
            const rail::Snapshot r = rail::snapshot();
            f |= linkproto::kPwrLite;
            if (r.servo_en) f |= linkproto::kPwrServoEn;
            if (r.estop_pressed) f |= linkproto::kPwrEstop;
            if (r.estop_latched) f |= linkproto::kPwrEstopLatched;
            if (r.rail_valid) {
                f |= linkproto::kPwrRailValid;
                t.rail_mv = r.rail_mv;
            }
        }
        t.pwr_flags = f;
    }
    if (ask.pose) {
        // Every bus joint, bus order; an unfitted servo reads 0.
        float q[obs::kNumBusJoints];
        uint32_t seq = 0;
        int64_t read_us = 0;
        if (g_joint_pose.read(q, seq, nullptr, &read_us) && seq != pose_seq_sent_) {
            pose_seq_sent_ = seq;
            memcpy(t.joints, q, sizeof t.joints);
            t.n_joints = static_cast<uint8_t>(linkproto::kNumJoints);
            t.t_us = timeFromBootUs(read_us);
        }
    }
    joints = t.n_joints != 0;
    return linkproto::encodeTelemetry(wire, t);
}

}  // namespace robot
