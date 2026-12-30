// walkref: the firmware's analytic walking reference (analytic9; analytic7 with the range at kRangeMax)
// against the Python controller.
//
// Two golden files (tools/gen_walkref_golden.py) hold closed-loop referee episodes: per tick the inputs the
// env handed walk_ref_analytic.wref_step (rounded to float32), the candidate policy's action where there is
// one, and the Python's outputs on those same inputs.
//   vectors/walkref_golden.bin     analytic7 (no range input): replayed with the range at kRangeMax
//   vectors/walkref_golden_v9.bin  analytic9 with the simulated range sensor (the reading is column 18)
// Each episode is replayed here from walkref::reset through walkref::tick and walkref::residual:
//   - every discrete branch (walkref.h kFlag*: moving, stepping, walking, the wall trigger, the reaction's
//     timer, standing, the stand calibration's gate, the swing of each foot; v9 also the range trigger, the
//     reaction's source and its back-off) must equal the Python's on every tick. The v7 file records bits
//     0..8; there the v9 bits must show no range trigger and no range reaction;
//   - the 12 targets, the reaction level h, its timer and rock_hat must stay within kTol of the Python's.
// The per-episode maximum errors are printed (the record quotes them).
//
// Plus the unit checks the golden files cannot make: the residual map's scales and clips, the stand
// re-zero's sign, the reaction held without the shoulders, reset, the range trigger's rules, and that any
// reading >= the trigger distance leaves the v7 episodes bit for bit as at kRangeMax.
#include <math.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

#include <vector>

#include "test_util.h"
#include "walkref/params.h"
#include "walkref/player.h"
#include "walkref/walkref.h"

#ifndef WALKREF_GOLDEN
#define WALKREF_GOLDEN "vectors/walkref_golden.bin"
#endif
#ifndef WALKREF_GOLDEN_V9
#define WALKREF_GOLDEN_V9 "vectors/walkref_golden_v9.bin"
#endif

namespace {

// rad (targets, h, rock_hat; the timer in s): the float32 port against the float64 Python, on the Python's
// own float32-rounded inputs. The worst tick of the committed file is printed below; see the record.
constexpr double kTol = 1e-4;

struct Episode {
    char name[33] = {};
    uint32_t n = 0, has_action = 0, seed = 0;
    float freq = 0.0f;
    std::vector<float> in, act, q, tgt, diag;
    std::vector<uint16_t> flags;
};

struct Golden {
    double dt = 0.0;
    float react_len = 0.0f;
    uint32_t n_in = 18;        // 18: analytic7 (WREFGLD1); 19: analytic9, + the range reading (WREFGLD2)
    std::vector<Episode> eps;
};

// the bits the v7 file records (kFlag* 0..7, the right foot's swing)
constexpr uint16_t kV7Bits = 0x1FF;

bool readAll(const char* path, std::vector<uint8_t>& buf) {
    FILE* f = fopen(path, "rb");
    if (!f) return false;
    uint8_t tmp[4096];
    size_t got;
    while ((got = fread(tmp, 1, sizeof tmp, f)) > 0) buf.insert(buf.end(), tmp, tmp + got);
    fclose(f);
    return true;
}

struct Reader {
    const std::vector<uint8_t>* b;
    size_t off = 0;
    bool ok = true;
    template <typename T>
    T get() {
        T v{};
        if (off + sizeof(T) > b->size()) {
            ok = false;
            return v;
        }
        memcpy(&v, b->data() + off, sizeof(T));
        off += sizeof(T);
        return v;
    }
    template <typename T>
    void arr(std::vector<T>& v, size_t n) {
        v.resize(n);
        if (off + n * sizeof(T) > b->size()) {
            ok = false;
            return;
        }
        memcpy(v.data(), b->data() + off, n * sizeof(T));
        off += n * sizeof(T);
    }
};

bool load(const char* path, Golden& g) {
    std::vector<uint8_t> b;
    if (!readAll(path, b)) {
        fprintf(stderr, "walkref: cannot read %s\n", path);
        return false;
    }
    Reader r{&b};
    char magic[8];
    for (char& c : magic) c = static_cast<char>(r.get<uint8_t>());
    const bool v7 = memcmp(magic, "WREFGLD1", 8) == 0, v9 = memcmp(magic, "WREFGLD2", 8) == 0;
    if (!v7 && !v9) {
        fprintf(stderr, "walkref: %s is not a golden file\n", path);
        return false;
    }
    const uint32_t n_ep = r.get<uint32_t>();
    const uint32_t n_in = r.get<uint32_t>();
    g.dt = r.get<double>();
    g.react_len = r.get<float>();
    if (n_in != (v7 ? 18u : 19u) || n_ep > 64) return false;
    g.n_in = n_in;
    for (uint32_t k = 0; k < n_ep && r.ok; ++k) {
        Episode e;
        for (int i = 0; i < 32; ++i) e.name[i] = static_cast<char>(r.get<uint8_t>());
        e.n = r.get<uint32_t>();
        e.has_action = r.get<uint32_t>();
        e.freq = r.get<float>();
        e.seed = r.get<uint32_t>();
        if (e.n > 100000) return false;
        r.arr(e.in, size_t(e.n) * n_in);
        if (e.has_action) r.arr(e.act, size_t(e.n) * 12);
        r.arr(e.q, size_t(e.n) * 12);
        if (e.has_action) r.arr(e.tgt, size_t(e.n) * 12);
        r.arr(e.diag, size_t(e.n) * 3);
        r.arr(e.flags, e.n);
        r.off = (r.off + 3) / 4 * 4;
        g.eps.push_back(e);
    }
    if (!r.ok || r.off != b.size()) {
        fprintf(stderr, "walkref: %s is truncated or has trailing bytes\n", path);
        return false;
    }
    return true;
}

// the golden row -> the tick's input (legerr: the goal carries it, the reading is 0, so goal - reading is
// the Python's legerr exactly)
walkref::Input inputOf(const float* row, float freq, double dt, uint32_t n_in = 18) {
    walkref::Input in;
    in.range = n_in > 18 ? row[18] : walkref::kRangeMax;
    for (int i = 0; i < 3; ++i) in.cmd[i] = row[i];
    in.phase = row[3];
    in.freq = freq;
    for (int i = 0; i < 3; ++i) in.up[i] = row[4 + i];
    for (int i = 0; i < 3; ++i) in.gyro[i] = row[7 + i];
    in.shoulder[0] = row[10];
    in.shoulder[1] = row[11];
    static const int kCal[6] = {2, 3, 4, 8, 9, 10};
    for (int j = 0; j < 6; ++j) in.leg_goal[kCal[j]] = row[12 + j];
    in.dt = dt;
    return in;
}

uint16_t flagsOf(const walkref::Output& o) {
    return static_cast<uint16_t>(o.flags | (o.swing_r ? 0x100u : 0u));
}

// a range reading that cannot trigger (>= kRgX), drawn per tick: the v7 episodes must not change by a bit
float inertRange(uint32_t& lcg) {
    lcg = lcg * 1664525u + 1013904223u;
    const float u = float(lcg >> 8) * (1.0f / 16777216.0f);
    return walkref::gen::kRgX + u * (walkref::kRangeMax - walkref::gen::kRgX);
}

void testGolden(const char* path, uint32_t want_n_in) {
    Golden g;
    const bool ok = load(path, g);
    CHECK(ok);
    if (!ok) return;
    CHECK(g.dt == 0.02);
    CHECK(!g.eps.empty());
    CHECK(g.n_in == want_n_in);
    const bool v9 = g.n_in == 19;
    printf("walkref golden %s: %zu episodes, dt %.3f s, tolerance %.0e\n", v9 ? "v9" : "v7", g.eps.size(), g.dt,
           kTol);
    printf("  %-24s %6s %10s %10s %10s %10s  %s\n", "episode", "ticks", "max|dq|", "max|dtgt|", "max|dh|",
           "max|drock|", "branches (mismatched ticks, first)");
    uint32_t lcg = 12345u;
    double file_eq = 0.0, file_et = 0.0;
    uint32_t file_ticks = 0;
    for (const Episode& e : g.eps) {
        walkref::State s, s_in;
        walkref::reset(s);
        walkref::reset(s_in);
        double eq = 0.0, et = 0.0, eh = 0.0, er = 0.0, etm = 0.0;
        uint32_t worst_tick = 0, bad = 0, first_bad = 0, inert_bad = 0;
        uint16_t first_got = 0, first_want = 0;
        uint32_t n_rtrig = 0, n_atrig = 0, n_back = 0, n_rreact = 0, n_noret = 0, n_freeze = 0, n_cal = 0;
        for (uint32_t t = 0; t < e.n; ++t) {
            const float* row = &e.in[size_t(t) * g.n_in];
            const walkref::Input in = inputOf(row, e.freq, g.dt, g.n_in);
            walkref::Output o;
            walkref::tick(s, in, o);
            if (!v9) {
                // the same tick with an inert reading: bit for bit the kRangeMax result
                walkref::Input in2 = in;
                in2.range = inertRange(lcg);
                walkref::Output o2;
                walkref::tick(s_in, in2, o2);
                bool same = o.flags == o2.flags && o.h == o2.h && o.rock_hat == o2.rock_hat;
                for (int j = 0; j < 12; ++j) same = same && o.q[j] == o2.q[j];
                inert_bad += same ? 0u : 1u;
            } else if (row[18] >= walkref::kRangeMax) {
                ++n_noret;
            }
            n_rtrig += (o.flags & walkref::kFlagRangeTrigger) != 0;
            n_atrig += (o.flags & walkref::kFlagTrigger) && !(o.flags & walkref::kFlagRangeTrigger);
            n_back += (o.flags & walkref::kFlagBackOff) != 0;
            n_rreact += (o.flags & walkref::kFlagRangeReact) && (o.flags & walkref::kFlagReacting);
            n_freeze += (o.flags & walkref::kFlagStepping) != 0;
            n_cal += (o.flags & walkref::kFlagCalActive) != 0;
            for (int j = 0; j < 12; ++j) {
                const double d = fabs(double(o.q[j]) - double(e.q[size_t(t) * 12 + size_t(j)]));
                if (d > eq) {
                    eq = d;
                    worst_tick = t;
                }
            }
            if (e.has_action) {
                float tgt[12];
                walkref::residual(o.q, &e.act[size_t(t) * 12], tgt);
                for (int j = 0; j < 12; ++j)
                    et = fmax(et, fabs(double(tgt[j]) - double(e.tgt[size_t(t) * 12 + size_t(j)])));
            }
            eh = fmax(eh, fabs(double(o.h) - double(e.diag[size_t(t) * 3 + 0])));
            etm = fmax(etm, fabs(s.tmr - double(e.diag[size_t(t) * 3 + 1])));
            er = fmax(er, fabs(double(o.rock_hat) - double(e.diag[size_t(t) * 3 + 2])));
            const uint16_t all = flagsOf(o), want = e.flags[t];
            // v7 file: bits 0..8 compared; the v9 bits must say "no range trigger, no range reaction"
            const uint16_t got = v9 ? all : uint16_t(all & kV7Bits);
            const bool range_bits = !v9 && (all & (walkref::kFlagRangeTrigger | walkref::kFlagRangeReact));
            if (got != want || range_bits) {
                if (!bad) {
                    first_bad = t;
                    first_got = got;
                    first_want = want;
                }
                ++bad;
            }
        }
        char br[96];
        if (bad)
            snprintf(br, sizeof br, "%u, first tick %u (got 0x%03x want 0x%03x)", bad, first_bad, first_got,
                     first_want);
        else
            snprintf(br, sizeof br, "all equal");
        char tg[16];
        if (e.has_action)
            snprintf(tg, sizeof tg, "%10.2e", et);
        else
            snprintf(tg, sizeof tg, "%10s", "-");
        printf("  %-24s %6u %10.2e %s %10.2e %10.2e  %s  (worst q at tick %u)\n", e.name, e.n, eq, tg, eh, er,
               br, worst_tick);
        printf("  %-24s triggers range %u arm %u, back-off ticks %u, range-reaction ticks %u, baseline frozen "
               "%u, cal %u", "", n_rtrig, n_atrig, n_back, n_rreact, n_freeze, n_cal);
        if (v9)
            printf(", no-return ticks %u\n", n_noret);
        else
            printf(", inert-range ticks differing %u\n", inert_bad);
        CHECK(inert_bad == 0);
        CHECK(bad == 0);
        CHECK(eq <= kTol);
        CHECK(et <= kTol);
        CHECK(eh <= kTol);
        CHECK(etm <= kTol);
        CHECK(er <= kTol);
        file_eq = fmax(file_eq, eq);
        file_et = fmax(file_et, et);
        file_ticks += e.n;
    }
    printf("  all %u ticks: max|dq| %.2e, max|dtgt| %.2e\n", file_ticks, file_eq, file_et);
}

// v9's range trigger, against the Python's rules (walk_ref_analytic.range_trigger8 / react_step9)
void walkForward(walkref::State& s, walkref::Input& in, walkref::Output& o, int ticks) {
    for (int t = 0; t < ticks; ++t) {
        in.phase = fmodf(in.phase + 2.0f * 3.14159265f * 0.02f * 0.75f + 3.14159265f, 6.2831853f) - 3.14159265f;
        walkref::tick(s, in, o);
    }
}

void testRangeTrigger() {
    using namespace walkref;
    State s;
    reset(s);
    Input in;
    Output o;
    // armed from the start (rg_arm 0) but only while walking: a near reading at the stand does nothing
    // (2.4 s of it, so that the arms' 4 s arming has passed by the arm-override check below)
    in.range = 0.1f;
    walkForward(s, in, o, 120);
    CHECK(!(o.flags & kFlagTrigger) && s.tmr == 0.0 && !s.rg_kind);
    // walking forward: the engagement passes 0.5 (stepping) -> the first tick it may fire, it fires
    in.cmd[0] = 0.12f;
    in.cmd[2] = -0.2f;                    // turning right: the range turn goes the command's way
    int fired_at = -1;
    for (int t = 0; t < 200 && fired_at < 0; ++t) {
        walkForward(s, in, o, 1);
        if (o.flags & kFlagTrigger) fired_at = t;
    }
    CHECK(fired_at > 0);
    CHECK(o.flags & kFlagRangeTrigger);
    CHECK(o.flags & kFlagWalking);
    CHECK(o.flags & kFlagRangeReact);
    CHECK(o.flags & kFlagBackOff);
    CHECK(s.rg_kind && s.side == -1.0f);
    CHECK(s.tmr == gen::kRgBackD + gen::kRgTurnD);     // 0.3 + 1.5 in float64
    // still near during the reaction: no re-trigger (rg_idle 1); the back-off lasts rg_back (15 ticks)
    int back = 1, react = 1;
    for (int t = 0; t < 200; ++t) {
        walkForward(s, in, o, 1);
        CHECK(!(o.flags & kFlagTrigger));
        if (!(o.flags & kFlagReacting)) break;
        back += (o.flags & kFlagBackOff) != 0;
        ++react;
    }
    // (which side of the tie the float64 countdown ends on is the golden file's business: exact there)
    CHECK(back == 15 || back == 16);      // 0.3 s
    CHECK(react == 90 || react == 91);    // 1.8 s
    printf("walkref range reaction: back-off %d ticks, reaction %d ticks\n", back, react);
    // the timer is out: the next tick fires again (the reading is still under rg_x)
    walkForward(s, in, o, 1);
    CHECK(o.flags & kFlagRangeTrigger);
    // an arm touch during a range reaction takes over: the arm's timer and side, the source back to the arm
    walkForward(s, in, o, 5);
    in.shoulder[1] = s.sh_base[1] + 0.01f;   // the right shoulder pushed: turn left
    walkForward(s, in, o, 1);
    CHECK((o.flags & kFlagTrigger) && !(o.flags & kFlagRangeTrigger) && !(o.flags & kFlagRangeReact));
    CHECK(s.tmr == 2.5 && s.side == 1.0f && !s.rg_kind);
    // the threshold is strict (reading < rg_x); a NaN never fires; nothing fires backing or standing
    State s2;
    reset(s2);
    Input in2;
    in2.cmd[0] = 0.12f;
    in2.range = gen::kRgX;
    walkForward(s2, in2, o, 150);
    CHECK(s2.tmr == 0.0 && !(o.flags & kFlagReacting) && (o.flags & kFlagWalking));
    in2.range = nanf("");
    walkForward(s2, in2, o, 20);
    CHECK(s2.tmr == 0.0);
    in2.range = 0.1f;
    in2.cmd[0] = gen::kRxVmin;            // not "forward" (vx > rx_vmin)
    walkForward(s2, in2, o, 5);
    CHECK(s2.tmr == 0.0);
    // without the shoulders (Python arm=None) the range trigger does not run either
    in2.cmd[0] = 0.12f;
    in2.have_shoulders = false;
    walkForward(s2, in2, o, 5);
    CHECK(s2.tmr == 0.0 && !(o.flags & kFlagTrigger));
    in2.have_shoulders = true;
    walkForward(s2, in2, o, 1);
    CHECK((o.flags & kFlagRangeTrigger) && s2.side == 1.0f);    // straight: left
}

void testResidual() {
    using namespace walkref::gen;
    float q[12], a[12], t[12];
    for (int j = 0; j < 12; ++j) {
        q[j] = 0.5f * (kLo[j] + kHi[j]);
        a[j] = 1.0f;
    }
    walkref::residual(q, a, t);
    for (int j = 0; j < 12; ++j) CHECK_NEAR(t[j], q[j] + kResScale[j], 1e-7);
    // the pitch chain carries 0.05, the rest 0.15 (walk_ref_residual_pitch, walk_ref_residual)
    for (int j = 0; j < 12; ++j) {
        const int k = j % 6;
        CHECK_NEAR(kResScale[j], (k >= 2 && k <= 4) ? 0.05 : 0.15, 1e-7);
    }
    // an action beyond +-1 is clipped first; the target is clipped to the policy range
    for (int j = 0; j < 12; ++j) a[j] = -7.0f;
    walkref::residual(q, a, t);
    for (int j = 0; j < 12; ++j) CHECK_NEAR(t[j], q[j] - kResScale[j], 1e-7);
    for (int j = 0; j < 12; ++j) {
        q[j] = kHi[j];
        a[j] = 1.0f;
    }
    walkref::residual(q, a, t);
    for (int j = 0; j < 12; ++j) CHECK(t[j] == kHi[j]);
}

void testStandAndHolds() {
    walkref::State s;
    walkref::reset(s);
    CHECK(s.eng[0] == 0.0 && s.eng[1] == 0.0 && !s.fb_seeded && !s.rx_seeded && s.rock_hat == 0.0f);
    walkref::Input in;
    walkref::Output o;
    // a stand with no leg error: no engagement, no reaction, rock_hat stays 0, the targets symmetric in
    // the pitch chain (L and R hip pitch, knee, ankle equal: the sag feed-forward is on the rolls only)
    for (int t = 0; t < 100; ++t) walkref::tick(s, in, o);
    CHECK(s.eng[0] == 0.0 && s.eng[1] == 0.0);
    CHECK(o.h == 0.0f && o.rock_hat == 0.0f);
    CHECK((o.flags & walkref::kFlagStanding) && (o.flags & walkref::kFlagCalActive));
    for (int j = 2; j <= 4; ++j) CHECK_NEAR(o.q[j], o.q[j + 6], 1e-6);
    // a forced rock: the left leg's tilt error positive -> rock_hat goes positive and the left leg's
    // targets move by -rock_hat x kCalW (its hip pitch up, knee down, ankle up)
    float q0[12];
    memcpy(q0, o.q, sizeof q0);
    in.leg_goal[4] = -0.03f;   // e_ankle(L) = -0.03 -> tilt(e_L) = +0.03, rock = +0.015
    CHECK_NEAR(walkref::measuredRock(in.leg_pos, in.leg_goal), 0.015, 1e-7);
    // an integrator: + dt / cal_tau x the measured rock per tick (0.0015), so 10 ticks give 0.015 (on the
    // robot the re-zero then takes the measured rock back toward 0); a steady error runs into the clip
    for (int t = 0; t < 10; ++t) walkref::tick(s, in, o);
    CHECK_NEAR(o.rock_hat, 0.015, 1e-6);
    CHECK_NEAR(o.q[2] - q0[2], 0.015 / 3.0, 1e-6);
    CHECK_NEAR(o.q[3] - q0[3], -0.015 / 3.0, 1e-6);
    CHECK_NEAR(o.q[8] - q0[8], -0.015 / 3.0, 1e-6);
    for (int t = 0; t < 100; ++t) walkref::tick(s, in, o);
    CHECK(o.rock_hat == walkref::gen::kCalMax);
    // without the legs' errors the estimate holds
    in.have_legs = false;
    in.leg_goal[4] = 0.5f;
    const float rk = o.rock_hat;
    for (int t = 0; t < 50; ++t) walkref::tick(s, in, o);
    CHECK(o.rock_hat == rk);
    // walking forward with a shoulder pushed but no shoulders reported: no reaction, its state held
    in.have_legs = true;
    in.leg_goal[4] = 0.0f;
    in.have_shoulders = false;
    in.cmd[0] = 0.12f;
    in.shoulder[0] = 0.2f;
    for (int t = 0; t < 400; ++t) {
        in.phase = fmodf(in.phase + 2.0f * 3.14159265f * 0.02f * 0.75f + 3.14159265f, 6.2831853f) - 3.14159265f;
        walkref::tick(s, in, o);
    }
    CHECK(o.flags & walkref::kFlagWalking);
    CHECK(o.h == 0.0f && s.tmr == 0.0 && s.sh_base[0] == 0.0f);
    // ... and with them (armed: 4 s since the start have passed), the left shoulder 0.01 rad off its
    // baseline triggers the reaction
    in.have_shoulders = true;
    in.shoulder[0] = 0.0f;
    walkref::tick(s, in, o);
    CHECK(!(o.flags & walkref::kFlagTrigger));
    in.shoulder[0] = 0.01f;
    walkref::tick(s, in, o);
    CHECK(o.flags & walkref::kFlagTrigger);
    CHECK(s.side == -1.0f);               // the left shoulder pushed: turn right
    CHECK(s.tmr == 2.5);
    CHECK_NEAR(o.h, 0.25, 1e-6);          // dt / rx_rise = 0.02 / 0.08
}

}  // namespace

// walkref::Player: the rules main/ctrl_task.cpp runs the reference by (walkref/player.h).
namespace {

using walkref::Player;

walkref::Sensed sensed() {
    walkref::Sensed s;
    s.legs_ok = s.shoulder_ok[0] = s.shoulder_ok[1] = true;
    return s;
}

float nextPhase(float p) {
    return fmodf(p + 2.0f * 3.14159265f * 0.02f * 0.75f + 3.14159265f, 6.2831853f) - 3.14159265f;
}

// Every v7 episode through the player as the control loop drives it (the start hold off: the episodes
// start as they were recorded): the targets are the Python env's.
void testPlayerGolden() {
    Golden g;
    CHECK(load(WALKREF_GOLDEN, g));
    double worst = 0.0;
    uint32_t ticks = 0;
    for (const Episode& e : g.eps) {
        if (!e.has_action) continue;
        Player p;
        p.setStartHold(0.0f);
        for (uint32_t t = 0; t < e.n; ++t) {
            const walkref::Input in = inputOf(&e.in[size_t(t) * g.n_in], e.freq, g.dt, g.n_in);
            walkref::Sensed s = sensed();
            memcpy(s.up, in.up, sizeof s.up);
            memcpy(s.gyro, in.gyro, sizeof s.gyro);
            memcpy(s.shoulder, in.shoulder, sizeof s.shoulder);
            p.wrote(in.leg_goal);              // the reading is 0: the goal carries the recorded error
            float cmd[3] = {in.cmd[0], in.cmd[1], in.cmd[2]}, tgt[12];
            p.gate(true, cmd);
            p.tick(cmd, in.phase, in.freq, s);
            p.target(&e.act[size_t(t) * 12], tgt);
            for (int j = 0; j < 12; ++j)
                worst = fmax(worst, fabs(double(tgt[j]) - double(e.tgt[size_t(t) * 12 + size_t(j)])));
            ++ticks;
        }
    }
    printf("walkref player: %u policy ticks, max|dtgt| %.2e\n", ticks, worst);
    CHECK(ticks > 1000);
    CHECK(worst <= kTol);
}

void testPlayerStartHold() {
    Player p;
    walkref::Sensed s = sensed();
    float phase = 0.0f;
    const float zero[12] = {};
    const auto run = [&](bool settled, float vx) {
        float cmd[3] = {vx, 0.0f, 0.3f};
        p.gate(settled, cmd);
        p.tick(cmd, phase, 0.75f, s);
        p.wrote(zero);
        phase = nextPhase(phase);
        return cmd[0];
    };
    // the takeover ramp (50 ticks) does not count: a stand of 60 ticks (1.2 s) after it does
    for (int t = 0; t < 50; ++t) CHECK(run(false, 0.12f) == 0.0f);
    CHECK(!p.shouldersUsed() && !p.legsUsed());        // nothing learnt from a moving start
    CHECK(p.state().t_on == 0.0 && p.state().rock_hat == 0.0f);
    int held = 0;
    while (run(true, 0.12f) == 0.0f) ++held;
    CHECK_EQ(held, 60);
    CHECK(!p.holding());
    CHECK(p.shouldersUsed() && p.legsUsed());
    // then it walks, and after a stop the reference comes back to its stand within 1.1 s
    for (int t = 0; t < 150; ++t) run(true, 0.12f);
    CHECK(p.output().flags & walkref::kFlagWalking);
    CHECK(!p.standing());
    int stop = 0;
    float cmd[3];
    do {
        cmd[0] = cmd[1] = cmd[2] = 0.0f;
        p.gate(true, cmd);
        p.tick(cmd, phase, 0.75f, s);
        phase = nextPhase(phase);
    } while (!p.standing() && ++stop < 200);
    printf("walkref player: standing %d ticks after the stop command\n", stop);
    CHECK(stop > 0 && stop <= 55);
    // limp or a new arm: from the beginning, the hold included
    p.stop();
    CHECK(p.holding() && p.state().t_on == 0.0 && !p.legsUsed());
    CHECK(run(true, 0.12f) == 0.0f);
    CHECK(!p.legsUsed());                       // nothing written yet on the first tick
    run(true, 0.12f);
    CHECK(p.legsUsed());
}

void testPlayerInputs() {
    Player p;
    p.setStartHold(0.0f);
    walkref::Sensed s = sensed();
    float phase = 0.0f;
    const float zero[12] = {};
    const auto run = [&](int ticks) {
        for (int t = 0; t < ticks; ++t) {
            float cmd[3] = {0.12f, 0.0f, 0.0f};
            p.gate(true, cmd);
            p.tick(cmd, phase, 0.75f, s);
            p.wrote(zero);
            phase = nextPhase(phase);
        }
    };
    s.shoulder[0] = s.shoulder[1] = -0.26f;
    run(250);                                    // 5 s: past the detector's 4 s arming
    CHECK(!p.reacting());
    // a shoulder that misses replies keeps its last angle: no wall is seen in the gap, however wrong the
    // value that comes with it, and the wall reaction stays on for 10 ticks
    s.shoulder_ok[1] = false;
    s.shoulder[1] = 1.0f;
    run(10);
    CHECK(p.shouldersUsed() && !p.reacting());
    run(1);
    CHECK(!p.shouldersUsed() && !p.reacting());
    s.shoulder_ok[1] = true;
    s.shoulder[1] = -0.26f;
    run(1);
    CHECK(p.shouldersUsed() && !p.reacting());
    // pushed: the reaction starts, and lets go once its command has faded
    s.shoulder[1] = -0.26f + 0.01f;
    run(1);
    CHECK(p.reacting() && (p.output().flags & walkref::kFlagTrigger));
    s.shoulder[1] = -0.26f;
    run(124);
    CHECK(p.reacting());
    run(40);
    CHECK(!p.reacting());
    // a leg reply missing: the stand calibration sits that tick out
    s.legs_ok = false;
    run(1);
    CHECK(!p.legsUsed());
    // the reference alone
    float a[12], with[12], without[12];
    for (float& v : a) v = 1.0f;
    p.target(a, with);
    p.target(a, without, true);
    for (int j = 0; j < 12; ++j) {
        CHECK_NEAR(without[j], p.output().q[j], 1e-7);
        CHECK(with[j] >= without[j]);
    }
}

// The flail guard's stand: no residual can take the target 15 deg away from it.
void testStandPose() {
    float q[12];
    walkref::standPose(q);
    printf("walkref stand pose, deg:");
    for (float v : q) printf(" %.2f", double(v) * 57.29578);
    printf("\n");
    for (int j = 0; j < 12; ++j) {
        CHECK(q[j] > walkref::gen::kLo[j] && q[j] < walkref::gen::kHi[j]);
        CHECK(walkref::gen::kResScale[j] + walkref::gen::kCalMax / 3.0f < 15.0f / 57.29578f);
    }
}

}  // namespace

// libwalkref_sil's C ABI (walkref_sil.cpp, linked in here under the sanitizers): the same outputs as the
// component called directly, on the first golden episode with an action
extern "C" {
int walkref_sil_abi(void);
int walkref_sil_state_size(void);
void walkref_sil_reset(void* st);
void walkref_sil_tick(void* st, const float* in18, float freq, double dt, float* q, float* diag, uint16_t* flags);
void walkref_sil_tick_range(void* st, const float* in18, float range, float freq, double dt, float* q, float* diag,
                            uint16_t* flags);
void walkref_sil_residual(const float* q, const float* action, float* target);
}

namespace {

// both ticks (ABI 1's without the range, ABI 2's with it) against the direct calls, on the first policy
// episode of each file
void testSilAbiOn(const char* path) {
    Golden g;
    if (!load(path, g)) return;
    for (const Episode& e : g.eps) {
        if (!e.has_action) continue;
        alignas(walkref::State) unsigned char buf[sizeof(walkref::State)];
        walkref_sil_reset(buf);
        walkref::State s;
        walkref::reset(s);
        bool same = true;
        for (uint32_t t = 0; t < e.n; ++t) {
            const float* row = &e.in[size_t(t) * g.n_in];
            float q[12], diag[3], tgt[12], tgt2[12];
            uint16_t fl = 0;
            if (g.n_in > 18)
                walkref_sil_tick_range(buf, row, row[18], e.freq, g.dt, q, diag, &fl);
            else
                walkref_sil_tick(buf, row, e.freq, g.dt, q, diag, &fl);
            walkref::Output o;
            walkref::tick(s, inputOf(row, e.freq, g.dt, g.n_in), o);
            walkref_sil_residual(q, &e.act[size_t(t) * 12], tgt);
            walkref::residual(o.q, &e.act[size_t(t) * 12], tgt2);
            for (int j = 0; j < 12; ++j) same = same && q[j] == o.q[j] && tgt[j] == tgt2[j];
            same = same && fl == flagsOf(o) && diag[0] == o.h && diag[2] == o.rock_hat;
        }
        CHECK(same);
        break;
    }
}

void testSilAbi() {
    CHECK_EQ(walkref_sil_abi(), 2);
    CHECK_EQ(walkref_sil_state_size(), int(sizeof(walkref::State)));
    testSilAbiOn(WALKREF_GOLDEN);
    testSilAbiOn(WALKREF_GOLDEN_V9);
}

}  // namespace

int main() {
    testResidual();
    testStandAndHolds();
    testRangeTrigger();
    testGolden(WALKREF_GOLDEN, 18);
    testGolden(WALKREF_GOLDEN_V9, 19);
    testSilAbi();
    testPlayerGolden();
    testPlayerStartHold();
    testPlayerInputs();
    testStandPose();
    printf("walkref sizeof State %zu, Input %zu, Output %zu\n", sizeof(walkref::State), sizeof(walkref::Input),
           sizeof(walkref::Output));
    return testutil::report("walkref");
}
