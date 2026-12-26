// libwalkref_sil: the firmware walking reference (components/walkref) behind a C ABI for ctypes, so the
// CPU referee env can run its walk_ref through the C port instead of sim/walk_ref_analytic.py
// (tools/walkref_sil_compare.py). Host-only glue, never flashed; the component source is compiled as the
// firmware compiles it. Not the firmware SIL (libctrl_sil): the observation and the policy stay in Python
// here -- docs/design-v6/2026-12-24-walk-ref-firmware.md section 6 says what the full SIL path lacks.
//
// The state is the caller's buffer (walkref_sil_state_size bytes), so one process can run several envs.
#include <stdint.h>
#include <string.h>

#include <new>

#include "walkref/walkref.h"

extern "C" {

// 2: v9's range input (walkref_sil_tick_range), flags bits 9..11
int walkref_sil_abi(void) { return 2; }

int walkref_sil_state_size(void) { return static_cast<int>(sizeof(walkref::State)); }

void walkref_sil_reset(void* st) {
    auto* s = new (st) walkref::State();
    walkref::reset(*s);
}

// in18: cmd vx vy wz, phase, up xyz, gyro xyz, shoulder L R, legerr (L hip_pitch, knee, ankle, R hip_pitch,
// knee, ankle; goal - reading); range: v9's forward range reading, m (walkref::kRangeMax: no return / no
// sensor). Writes q[12] (LEG_JOINTS order), diag[3] (h, timer, rock_hat) and the flags (walkref.h kFlag*:
// bit 8 the right foot in swing, bits 9..11 the range trigger, the range reaction, the back-off).
void walkref_sil_tick_range(void* st, const float* in18, float range, float freq, double dt, float* q,
                            float* diag, uint16_t* flags) {
    auto* s = static_cast<walkref::State*>(st);
    walkref::Input in;
    in.range = range;
    for (int i = 0; i < 3; ++i) in.cmd[i] = in18[i];
    in.phase = in18[3];
    in.freq = freq;
    for (int i = 0; i < 3; ++i) in.up[i] = in18[4 + i];
    for (int i = 0; i < 3; ++i) in.gyro[i] = in18[7 + i];
    in.shoulder[0] = in18[10];
    in.shoulder[1] = in18[11];
    static const int kCal[6] = {2, 3, 4, 8, 9, 10};
    for (int j = 0; j < 6; ++j) in.leg_goal[kCal[j]] = in18[12 + j];
    in.dt = dt;
    walkref::Output o;
    walkref::tick(*s, in, o);
    memcpy(q, o.q, sizeof o.q);
    diag[0] = o.h;
    diag[1] = static_cast<float>(s->tmr);
    diag[2] = o.rock_hat;
    *flags = static_cast<uint16_t>(o.flags | (o.swing_r ? 0x100u : 0u));
}

// ABI 1's tick: no sensor (the range at kRangeMax), i.e. analytic7
void walkref_sil_tick(void* st, const float* in18, float freq, double dt, float* q, float* diag,
                      uint16_t* flags) {
    walkref_sil_tick_range(st, in18, walkref::kRangeMax, freq, dt, q, diag, flags);
}

void walkref_sil_residual(const float* q, const float* action, float* target) {
    walkref::residual(q, action, target);
}

}  // extern "C"
