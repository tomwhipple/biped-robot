// walkref: the firmware's analytic walking reference (analytic7) against the Python controller.
//
// The golden file (vectors/walkref_golden.bin, tools/gen_walkref_golden.py) holds closed-loop referee
// episodes: per tick the inputs the env handed walk_ref_analytic.wref_step (rounded to float32), the
// candidate policy's action where there is one, and the Python's outputs on those same inputs. Each
// episode is replayed here from walkref::reset through walkref::tick and walkref::residual:
//   - every discrete branch (walkref.h kFlag*: moving, stepping, walking, the wall trigger, the reaction's
//     timer, standing, the stand calibration's gate, the swing of each foot) must equal the Python's on
//     every tick;
//   - the 12 targets, the reaction level h, its timer and rock_hat must stay within kTol of the Python's.
// The per-episode maximum errors are printed (the record quotes them).
//
// Plus the unit checks the golden file cannot make: the residual map's scales and clips, the stand
// re-zero's sign, the reaction held without the shoulders, and reset.
#include <math.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

#include <vector>

#include "test_util.h"
#include "walkref/params.h"
#include "walkref/walkref.h"

#ifndef WALKREF_GOLDEN
#define WALKREF_GOLDEN "vectors/walkref_golden.bin"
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
    std::vector<Episode> eps;
};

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
    if (memcmp(magic, "WREFGLD1", 8) != 0) {
        fprintf(stderr, "walkref: %s is not a golden file\n", path);
        return false;
    }
    const uint32_t n_ep = r.get<uint32_t>();
    const uint32_t n_in = r.get<uint32_t>();
    g.dt = r.get<double>();
    g.react_len = r.get<float>();
    if (n_in != 18 || n_ep > 64) return false;
    for (uint32_t k = 0; k < n_ep && r.ok; ++k) {
        Episode e;
        for (int i = 0; i < 32; ++i) e.name[i] = static_cast<char>(r.get<uint8_t>());
        e.n = r.get<uint32_t>();
        e.has_action = r.get<uint32_t>();
        e.freq = r.get<float>();
        e.seed = r.get<uint32_t>();
        if (e.n > 100000) return false;
        r.arr(e.in, size_t(e.n) * 18);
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
walkref::Input inputOf(const float* row, float freq, double dt) {
    walkref::Input in;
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

void testGolden() {
    Golden g;
    const bool ok = load(WALKREF_GOLDEN, g);
    CHECK(ok);
    if (!ok) return;
    CHECK(g.dt == 0.02);
    CHECK(!g.eps.empty());
    printf("walkref golden: %zu episodes, dt %.3f s, tolerance %.0e\n", g.eps.size(), g.dt, kTol);
    printf("  %-24s %6s %10s %10s %10s %10s  %s\n", "episode", "ticks", "max|dq|", "max|dtgt|", "max|dh|",
           "max|drock|", "branches (mismatched ticks, first)");
    for (const Episode& e : g.eps) {
        walkref::State s;
        walkref::reset(s);
        double eq = 0.0, et = 0.0, eh = 0.0, er = 0.0, etm = 0.0;
        uint32_t worst_tick = 0, bad = 0, first_bad = 0;
        uint16_t first_got = 0, first_want = 0;
        for (uint32_t t = 0; t < e.n; ++t) {
            const walkref::Input in = inputOf(&e.in[size_t(t) * 18], e.freq, g.dt);
            walkref::Output o;
            walkref::tick(s, in, o);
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
            const uint16_t got = flagsOf(o), want = e.flags[t];
            if (got != want) {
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
        CHECK(bad == 0);
        CHECK(eq <= kTol);
        CHECK(et <= kTol);
        CHECK(eh <= kTol);
        CHECK(etm <= kTol);
        CHECK(er <= kTol);
    }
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

// libwalkref_sil's C ABI (walkref_sil.cpp, linked in here under the sanitizers): the same outputs as the
// component called directly, on the first golden episode with an action
extern "C" {
int walkref_sil_abi(void);
int walkref_sil_state_size(void);
void walkref_sil_reset(void* st);
void walkref_sil_tick(void* st, const float* in18, float freq, double dt, float* q, float* diag, uint16_t* flags);
void walkref_sil_residual(const float* q, const float* action, float* target);
}

namespace {

void testSilAbi() {
    CHECK_EQ(walkref_sil_abi(), 1);
    CHECK_EQ(walkref_sil_state_size(), int(sizeof(walkref::State)));
    Golden g;
    if (!load(WALKREF_GOLDEN, g)) return;
    for (const Episode& e : g.eps) {
        if (!e.has_action) continue;
        alignas(walkref::State) unsigned char buf[sizeof(walkref::State)];
        walkref_sil_reset(buf);
        walkref::State s;
        walkref::reset(s);
        bool same = true;
        for (uint32_t t = 0; t < e.n; ++t) {
            const float* row = &e.in[size_t(t) * 18];
            float q[12], diag[3], tgt[12], tgt2[12];
            uint16_t fl = 0;
            walkref_sil_tick(buf, row, e.freq, g.dt, q, diag, &fl);
            walkref::Output o;
            walkref::tick(s, inputOf(row, e.freq, g.dt), o);
            walkref_sil_residual(q, &e.act[size_t(t) * 12], tgt);
            walkref::residual(o.q, &e.act[size_t(t) * 12], tgt2);
            for (int j = 0; j < 12; ++j) same = same && q[j] == o.q[j] && tgt[j] == tgt2[j];
            same = same && fl == flagsOf(o) && diag[0] == o.h && diag[2] == o.rock_hat;
        }
        CHECK(same);
        break;
    }
}

}  // namespace

int main() {
    testResidual();
    testStandAndHolds();
    testGolden();
    testSilAbi();
    return testutil::report("walkref");
}
