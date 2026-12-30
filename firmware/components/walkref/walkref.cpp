// The analytic walking reference analytic9 (analytic7 at range = kRangeMax) -- see walkref.h. Each block
// names the Python function it ports (sim/walk_ref_analytic.py); the expressions keep the Python's order of
// operations where a branch depends on the result.
#include "walkref/walkref.h"

#include <math.h>

#include "walkref/params.h"

namespace walkref {

using namespace gen;

namespace {

constexpr float kPi = 3.14159265358979323846f;
constexpr float k2Pi = 6.28318530717958647692f;
constexpr float kDeg = 0.01745329251994329577f;
// the reaction's full length from a trigger (react_len, v4+): rx_pause + rx_back + rx_turn
constexpr double kReactLen = static_cast<double>(kRxPause) + static_cast<double>(kRxBack) +
                             static_cast<double>(kRxTurn);
// v9: a range reaction's length (react_step9: rg_back + rg_turn, summed in float64 like the Python's)
constexpr double kRangeReactLen = kRgBackD + kRgTurnD;

inline float clipf(float x, float lo, float hi) { return fminf(fmaxf(x, lo), hi); }

inline float smoothstep(float x) {
    x = clipf(x, 0.0f, 1.0f);
    return x * x * (3.0f - 2.0f * x);
}

inline float minJerk(float u) {
    u = clipf(u, 0.0f, 1.0f);
    return u * u * u * (10.0f - 15.0f * u + 6.0f * u * u);
}

// numpy's floor-mod: mod(a + pi, 2 pi) - pi, in [-pi, pi)
inline float wrapPi(float a) {
    float r = fmodf(a + kPi, k2Pi);
    if (r < 0.0f) r += k2Pi;
    return r - kPi;
}

// asin(sqrt(x)) for x in [0, 1]
inline float asinSqrt(float x) { return asinf(sqrtf(clipf(x, 0.0f, 1.0f))); }

// leg_ik: v the ankle-roll point in the pelvis frame, side +1 L / -1 R, yaw the hip yaw (its cos / sin
// given: the caller has them), sole_pitch the sole's pitch relative to the pelvis. The knee's two angles
// come from the half-angle forms of the Python's acos (1 - cos g = e (L2 + D - L1) / (2 L1 D) and
// 1 + cos(pi - b) = e (L1 + L2 + D) / (2 L1 L2), e = L1 + L2 - D): the same values, without acos's
// infinite slope at the straight leg, where the stand sits (the Python's clip leaves e = 1e-9 there).
void legIk(const float v[3], float side, float yaw, float cyaw, float syaw, float sole_pitch, float q[6]) {
    const float rx = v[0];
    const float ry = v[1] - side * kHipSep / 2.0f;
    const float rz = v[2] - kHipZ;
    const float dx = cyaw * rx + syaw * ry;          // Rz(-yaw) into the yawed leg frame
    const float dy = -syaw * rx + cyaw * ry;
    const float dz = rz + kDYawRoll;                 // from the hip roll axis point
    const float phi = atan2f(dy, -dz);
    const float rho = sqrtf(dy * dy + dz * dz);
    const float px = dx;
    const float pz = -rho + kDAnkle + kDRollPitch;
    constexpr float L1 = kThigh, L2 = kShank;
    const float dmin = fabsf(L1 - L2) + 1e-6f;
    const float draw = sqrtf(px * px + pz * pz);
    // D clipped to [dmin, L1 + L2 - 1e-9]: the straight-leg end through e (float32 cannot hold the 1e-9)
    const float e = fmaxf(fminf((L1 + L2) - draw, (L1 + L2) - dmin), 1e-9f);
    const float D = (L1 + L2) - e;
    const float alpha = atan2f(px, -pz);
    const float gamma = 2.0f * asinSqrt(e * (L2 + D - L1) / (4.0f * L1 * D));
    const float beta = 2.0f * asinSqrt(e * (L1 + L2 + D) / (4.0f * L1 * L2));
    const float q_hip = -(alpha + gamma);
    const float q_knee = -beta;
    q[0] = yaw;
    q[1] = phi;
    q[2] = q_hip;
    q[3] = q_knee;
    q[4] = sole_pitch + q_knee - q_hip;
    q[5] = -phi;
}

}  // namespace

void reset(State& s) { s = State(); }

float measuredRock(const float leg_pos[kNumLeg], const float leg_goal[kNumLeg]) {
    float e[kNumLeg];
    for (int j = 0; j < kNumLeg; ++j) e[j] = leg_goal[j] - leg_pos[j];
    // CAL_LEG_JOINTS: L hip_pitch (2), knee (3), ankle (4), R hip_pitch (8), knee (9), ankle (10)
    const float tl = -(e[4] - e[3] + e[2]);
    const float tr = -(e[10] - e[9] + e[8]);
    return 0.5f * (tl - tr);
}

void tick(State& s, const Input& in, Output& out) {
    const double dt = in.dt;
    const float dtf = static_cast<float>(dt);
    const float* cmd = in.cmd;
    uint16_t flags = 0;

    // ---- is_moving, cmd_step
    const bool mv = (fabsf(cmd[0]) > kStandBand) || (fabsf(cmd[1]) > kStandBand) || (fabsf(cmd[2]) > kStandBand);
    if (mv) flags |= kFlagMoving;
    const float kf = kTCmd > 0.0f ? 1.0f - expf(-dtf / kTCmd) : 1.0f;
    for (int i = 0; i < 3; ++i) s.cmdf[i] = s.cmdf[i] + kf * (cmd[i] - s.cmdf[i]);

    // ---- eng_step (double: see State)
    {
        const double e0 = s.eng[0], e1 = s.eng[1];
        const double s_up = fmin(e0 + dt / static_cast<double>(kTSwayOn), 1.0);
        const double l_up = e0 >= 1.0 ? fmin(e1 + dt / static_cast<double>(kTStepOn), 1.0) : e1;
        const double l_dn = fmax(e1 - dt / static_cast<double>(kTStepOff), 0.0);
        const double s_dn = e1 <= 0.0 ? fmax(e0 - dt / static_cast<double>(kTSwayOff), 0.0) : e0;
        s.eng[0] = mv ? s_up : s_dn;
        s.eng[1] = mv ? l_up : l_dn;
    }
    // (onset_step5 at on_gate 0 leaves the engagement as it is; its two timers are unused)
    const bool stepping = s.eng[1] > 0.0;
    const bool walking = s.eng[1] > 0.5;
    if (stepping) flags |= kFlagStepping;
    if (walking) flags |= kFlagWalking;
    const float gs = smoothstep(static_cast<float>(s.eng[0]));
    const float gl = smoothstep(static_cast<float>(s.eng[1]));

    // ---- fb_step2: tilt baseline, capture tilt, the three outputs (foot offsets 0: OFF_TERMS)
    float fb_ankle, fb_ankle_roll, fb_pitch;
    {
        const float tilt[2] = {asinf(clipf(in.up[0], -1.0f, 1.0f)), -asinf(clipf(in.up[1], -1.0f, 1.0f))};
        const bool seeded = s.fb_seeded;
        if (!seeded) {
            s.base[0] = tilt[0];
            s.base[1] = tilt[1];
        }
        const float tau = stepping ? kFbTauWalk : kFbTau;
        const float k = tau > 0.0f ? dtf / fmaxf(tau, dtf) : 0.0f;
        const float rate[2] = {in.gyro[1], in.gyro[0]};
        // cppcheck-suppress knownConditionTrueFalse -- a generated constant (fb_lp 0 today); the port keeps the term
        const float kl = kFbLp > 0.0f ? dtf / fmaxf(kFbLp, dtf) : 1.0f;
        float dev[2];
        for (int i = 0; i < 2; ++i) {
            s.base[i] = s.base[i] + k * (tilt[i] - s.base[i]);
            dev[i] = tilt[i] - s.base[i];
            const float cap_now = dev[i] + kTc * rate[i];
            s.cap[i] = seeded ? s.cap[i] + kl * (cap_now - s.cap[i]) : 0.0f;
        }
        s.fb_seeded = true;
        fb_ankle = clipf(kFbKa * s.cap[0], -kFbAMax, kFbAMax) * gl;
        fb_ankle_roll = clipf(kFbKr * s.cap[1], -kFbAMax, kFbAMax) * gl;
        fb_pitch = clipf(-kFbKh * dev[0], -kFbAMax, kFbAMax) * gl;
    }

    // ---- react_step9 + the reaction's command (v3, v4's pause, v5's ramp-in, v8's range trigger, v9's range
    //      reaction). At range >= kRgX the range trigger never fires, rg_kind stays false and this is v7's
    //      react_step tick for tick.
    float cmdw[3] = {s.cmdf[0], s.cmdf[1], s.cmdf[2]};
    float lift_scale = 1.0f;
    bool have_lift = false;
    if (in.have_shoulders) {
        if (!s.rx_seeded) {
            s.sh_base[0] = in.shoulder[0];
            s.sh_base[1] = in.shoulder[1];
        }
        float d[2];
        for (int i = 0; i < 2; ++i) {
            d[i] = in.shoulder[i] - s.sh_base[i];
            if (kAdAbs > 0.0f) d[i] = fabsf(d[i]);
        }
        const float dl = d[0], dr = d[1];
        const float x = fmaxf(dl, dr);
        s.t_on = fmin(s.t_on + dt, static_cast<double>(kAdArm));
        const bool fwd = cmd[0] > kRxVmin;
        const bool trig = (x >= kAdThr) && walking && fwd &&
                          (s.t_on >= static_cast<double>(kAdArm) - 0.5 * dt);
        // range_trigger8 (rg_side 0: the command's turn sign, left when 0), on the timer BEFORE this tick;
        // the reading compared in double with the float64 threshold, as the Python compares it. An arm
        // trigger on the same tick wins (react_step9: trig_r & ~trig).
        // cppcheck-suppress knownConditionTrueFalse -- a generated constant (rg_idle 1 today); the port keeps both
        const bool idle_ok = kRgIdle > 0.0f ? s.tmr <= 0.0 : true;
        const bool trig_r = !trig && (static_cast<double>(in.range) < kRgXD) && walking && fwd &&
                            (s.t_on >= kRgArmD - 0.5 * dt) && idle_ok;
        if (trig) {
            s.side = dr >= dl ? 1.0f : -1.0f;
            s.rg_kind = false;
            flags |= kFlagTrigger;
        } else if (trig_r) {
            s.side = cmd[2] >= 0.0f ? 1.0f : -1.0f;
            s.rg_kind = true;
            flags |= kFlagTrigger | kFlagRangeTrigger;
        }
        s.tmr = trig ? kReactLen : (trig_r ? kRangeReactLen : (fwd ? fmax(s.tmr - dt, 0.0) : 0.0));
        const bool running = s.tmr > 0.0;
        if (running) flags |= kFlagReacting;
        const bool rsrc = s.rg_kind;
        if (rsrc) flags |= kFlagRangeReact;
        if (s.tmr > (rsrc ? kRgTurnD : static_cast<double>(kRxTurn))) flags |= kFlagBackOff;
        s.h = running ? fminf(s.h + dtf / kRxRise, 1.0f) : fmaxf(s.h - dtf / kRxFall, 0.0f);
        const float kb = dtf / fmaxf(kAdTau, dtf);
        if (!running) {
            for (int i = 0; i < 2; ++i) s.sh_base[i] = s.sh_base[i] + kb * (in.shoulder[i] - s.sh_base[i]);
        }
        s.rx_seeded = true;
        const float tmrf = static_cast<float>(s.tmr);
        // the range reaction's own turn length, back-off speed and brace (v9 commits rg_turn, rg_ret, rg_lift at
        // the arm's values: only its back-off time differs; the port keeps the three terms)
        // cppcheck-suppress duplicateExpressionTernary -- generated constants (rg_turn = rx_turn 1.5 today)
        const float turn = rsrc ? kRgTurn : kRxTurn;
        // cppcheck-suppress duplicateExpressionTernary -- generated constants (rg_ret = rx_ret 0.05 today)
        const float ret = rsrc ? kRgRet : kRxRet;
        // cppcheck-suppress duplicateExpressionTernary -- generated constants (rg_lift = rx_lift 0.5 today)
        const float brace = rsrc ? kRgLift : kRxLift;
        const float wb = clipf((tmrf - turn) / fmaxf(kRxBlend, dtf), 0.0f, 1.0f);
        // posture4 at rx_ramp 0: the back-off from rx_pause after the trigger (the lean terms are 0); a range
        // reaction backs off at once
        const float sb =
            (rsrc || (kReactLen - s.tmr >= static_cast<double>(kRxPause) - 0.5 * dt)) ? 1.0f : 0.0f;
        const float rx[3] = {-ret * wb * sb, 0.0f * wb, s.side * kRxWz * (1.0f - wb)};
        // (slow9 at rg_slow 0 returns the filtered command unchanged)
        for (int i = 0; i < 3; ++i) cmdw[i] = (1.0f - s.h) * s.cmdf[i] + s.h * rx[i];
        lift_scale = 1.0f - brace * s.h * wb;
        have_lift = true;
    }

    // ---- the tracking gains (v2): the generator walks k x the command
    // cppcheck-suppress duplicateExpressionTernary -- a generated constant (k_back 1 today); the port keeps the term
    const float cmd3[3] = {cmdw[0] * (cmdw[0] < 0.0f ? kKBack : 1.0f), cmdw[1] * kKVy, cmdw[2] * kKWz};

    // ---- ref_feet
    float vx, vy, wz;
    {   // saturate
        const float vxm = cmd3[0] >= 0.0f ? kVxMax : kVxBack;
        const float r = fabsf(cmd3[0]) / vxm + fabsf(cmd3[1]) / kVyMax + fabsf(cmd3[2]) / kWzMax;
        const float sc = 1.0f / fmaxf(r, 1.0f);
        vx = cmd3[0] * sc;
        vy = cmd3[1] * sc;
        wz = cmd3[2] * sc;
    }
    const float vxm = vx >= 0.0f ? kVxMax : kVxBack;
    const float rsat = fabsf(vx) / vxm + fabsf(vy) / kVyMax + fabsf(wz) / kWzMax;
    const float rc = clipf(rsat, 0.0f, 1.0f);
    const float lift_amp = kLiftSlow - (kLiftSlow - kLift) * (rc * rc * rc);
    const float f = fmaxf(in.freq, 0.3f);
    constexpr float a0 = 0.5f * kPi * kDs;
    const float t_st = (1.0f + kDs) / (2.0f * f);
    const float Sx = vx * t_st * gl, Sy = vy * t_st * gl, Sw = wz * t_st * gl;
    const float stride = vx / (2.0f * f) * gl;
    const float drop = kStandDrop + (kDrop - kStandDrop) * gs;
    const float xt = kXTrunkStand + (kXTrunk - kXTrunkStand) * gs;
    const float pitch = kPitch * gs + fb_pitch;

    // the harmonic sums: sin / cos of k phase by rotation from one sin / cos
    float oy, ox;
    {   // sway_profile: odd harmonics 1..13 of (phase + sway_lead)
        const float ph = in.phase + kSwayLead;
        const float c1 = cosf(ph), s1 = sinf(ph);
        const float c2 = c1 * c1 - s1 * s1, s2 = 2.0f * s1 * c1;
        const float w = 2.0f * kPi * f;
        float ck = c1, sk = s1, tot = 0.0f;
        for (int i = 0; i < kNHarm; ++i) {
            const float kwt = kKyH[i] * w * kTc;
            tot = tot + kByH[i] * sk / (1.0f + kwt * kwt);
            const float cn = ck * c2 - sk * s2;
            sk = sk * c2 + ck * s2;
            ck = cn;
        }
        oy = -kSwayGain * kZmpY * tot / kKappaY * gs;
        // surge_profile: harmonics 1..7 of theta = 2 phase
        float ct, st;
        if (kSwayLead == 0.0f) {
            ct = c2;
            st = s2;
        } else {
            ct = cosf(2.0f * in.phase);
            st = sinf(2.0f * in.phase);
        }
        const float w2 = 4.0f * kPi * f;
        float cj = ct, sj = st, tx = 0.0f;
        for (int i = 0; i < kNHarm; ++i) {
            const float kwt = kKxH[i] * w2 * kTc;
            const float g = 1.0f / (1.0f + kwt * kwt);
            tx = tx + g * (kAxH[i] * cj + kBxH[i] * sj);
            const float cn = cj * ct - sj * st;
            sj = sj * ct + cj * st;
            cj = cn;
        }
        ox = kZmpXBeta * stride * tx / kKappaX;
    }

    const float cp = cosf(pitch), sp = sinf(pitch);
    float trap;
    {   // trap_wave(phase)
        const float p = wrapPi(in.phase);
        const float sg = p >= 0.0f ? 1.0f : -1.0f;
        const float ap = fabsf(p);
        const float m = fminf(ap, kPi - ap);
        trap = sg * (a0 > 0.0f ? clipf(m / a0, 0.0f, 1.0f) : 1.0f);
    }
    bool swing_r = false;
    for (int leg = 0; leg < 2; ++leg) {
        const float side = leg == 0 ? 1.0f : -1.0f;
        const float psi = wrapPi(in.phase + (leg == 0 ? 0.0f : kPi));
        const bool swing = (psi >= a0) && (psi <= kPi - a0);
        const float u = clipf((psi - a0) / (kPi * (1.0f - kDs)), 0.0f, 1.0f);
        float wst = fmodf(psi - (kPi - a0), k2Pi);
        if (wst < 0.0f) wst += k2Pi;
        wst = wst / (kPi * (1.0f + kDs));
        const float rr = kSwingMatch * (1.0f - kDs) / (1.0f + kDs);
        const float xi = swing ? -0.5f - rr * u + (1.0f + rr) * minJerk(u) : 0.5f - clipf(wst, 0.0f, 1.0f);
        float lift = 0.0f;
        if (swing) {
            const float sn = sinf(kPi * u);
            lift = lift_amp * gl * (sn * sn);
        }
        if (have_lift) lift = lift * lift_scale;
        const float yaw = Sw * xi + side * 0.5f * fabsf(Sw);
        const float y0 = side * (kHipSep / 2.0f + kYFoot);
        const float cy = cosf(yaw), sy = sinf(yaw);
        const float bx = -sy * y0, by = cy * y0;
        const float fx = bx - xt + Sx * xi - ox;
        const float fy = by + Sy * xi + side * 0.5f * fabsf(Sy) - oy;
        const float fz = kZAnkle0 + drop + lift;
        // ---- ref_q: the pelvis pitched, the leg's IK, the sag feed-forward, the stance-ankle feedback
        const float vp[3] = {cp * fx - sp * fz, fy, sp * fx + cp * fz};
        float* q = out.q + 6 * leg;
        legIk(vp, side, yaw, cy, sy, -pitch, q);
        const float sag = leg == 0 ? kSagL : kSagR;
        if (sag != 0.0f) {
            const float sh = 0.5f - side * 0.5f * trap * gl;     // gl = smoothstep(step engagement)
            const float r = sag * kDeg * sh * side;
            q[1] = q[1] + (1.0f - kSagAnkleShare) * r;
            q[5] = q[5] + kSagAnkleShare * r;
        }
        const float stance = swing ? 0.0f : 1.0f;
        q[4] = q[4] + stance * fb_ankle;
        q[5] = q[5] + stance * fb_ankle_roll;
        q[4] = clipf(q[4], -kAnkleMax, kAnkleMax);
        if (swing && leg == 0) flags |= kFlagSwingL;
        if (swing && leg == 1) {
            swing_r = true;
            flags |= kFlagSwingR;
        }
    }

    // ---- cal_step6 and the re-zero (v6)
    {
        const bool standing = (s.eng[0] <= 0.0) && (s.eng[1] <= 0.0) && !mv;
        s.t_stand = standing ? s.t_stand + dt : 0.0;
        if (standing) flags |= kFlagStanding;
        if (in.have_legs) {
            const float meas = measuredRock(in.leg_pos, in.leg_goal);
            const bool gate = standing && (s.t_stand >= static_cast<double>(kCalT0) - 0.5 * dt);
            if (gate) flags |= kFlagCalActive;
            const float inc = gate ? dtf / fmaxf(kCalTau, dtf) * meas : 0.0f * meas;
            s.rock_hat = clipf(s.rock_hat + inc, -kCalMax, kCalMax);
        }
        for (int j = 0; j < kNumLeg; ++j) out.q[j] = out.q[j] - s.rock_hat * kCalW[j];
    }
    out.flags = flags;
    out.h = s.h;
    out.rock_hat = s.rock_hat;
    out.swing_r = swing_r;
}

void residual(const float q_ref[kNumLeg], const float action[kNumLeg], float target[kNumLeg]) {
    for (int j = 0; j < kNumLeg; ++j) {
        const float a = clipf(action[j], -1.0f, 1.0f);
        target[j] = clipf(q_ref[j] + kResScale[j] * a, kLo[j], kHi[j]);
    }
}

}  // namespace walkref
