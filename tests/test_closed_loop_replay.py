"""experiments/roll-balance/closed_loop_replay.py: the pure parts (the firmware's dt and bus-step rounding, the phase
that maps back to a support state, the progress line, the seeds) and the firmware kernel against sim/trim_kernel.py
(skipped without libctrl_sil)."""
import math
import os
import sys

import numpy as np
import pytest

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.abspath(os.path.join(HERE, ".."))
sys.path.insert(0, os.path.join(ROOT, "experiments", "roll-balance"))
sys.path.insert(0, os.path.join(ROOT, "sim"))
import closed_loop_replay as C  # noqa: E402
import trim_kernel as K  # noqa: E402


def test_fw_dt_is_trimdt():
    t = np.array([0.0, 0.0201, 0.0432, 0.1582, 0.3001, 0.3041])
    dt = C.fw_dt(t)
    assert dt[0] == pytest.approx(0.02)
    assert dt[1] == pytest.approx(0.020) and dt[2] == pytest.approx(0.023)
    assert dt[3] == pytest.approx(0.100)            # a 115 ms stall: clamped to 100 ms
    assert dt[5] == pytest.approx(0.010)            # 4 ms: clamped up to 10 ms


def test_bal_ticks_rounds_like_lrintf():
    step = 2 * math.pi / 4096
    assert C.bal_ticks(10 * step, 1) == 10 and C.bal_ticks(10 * step, -1) == -10
    assert C.bal_ticks(2.4 * step, 1) == 2 and C.bal_ticks(2.6 * step, 1) == 3
    assert C.bal_ticks(-2.6 * step, 1) == -3
    assert C.bal_ticks(0.0, 1) == 0


@pytest.mark.parametrize("stance,progress,lowering", [
    ("L", 0.0, False), ("L", 0.37, False), ("L", 1.0, False), ("L", 1.0, True),
    ("R", 0.0, False), ("R", 0.81, False), ("R", 1.0, False), ("R", 1.0, True), (0, 1.0, False)])
def test_phase_for_maps_back_through_support_from_phase(stance, progress, lowering):
    phi = C.phase_for(stance, progress, lowering)
    st, pr, lo = K.support(np.float32(phi), np.array(True))
    want = {"L": 1.0, "R": -1.0, 0: 0.0}[stance]
    assert float(st) == want
    if stance:
        assert float(pr) == pytest.approx(progress, abs=5e-5) and bool(lo) == lowering


def test_fit_progress_is_the_ramp_line():
    t = np.arange(0, 1.5, 0.02)
    r = np.clip(0.01 + 0.885 * t, 0, 1)
    off, rate = C.fit_progress(t, 0, r)
    assert off == pytest.approx(0.01, abs=1e-6) and rate == pytest.approx(0.885, abs=1e-6)
    assert C.fit_progress(t[:3], 0, r[:3]) is None


def test_seeds_and_the_t_limit_from_the_replies():
    rows = [dict(cmd="trim T L 5.2", text="trim: T L = +5.20 deg (clipped to +-6.9)"),
            dict(cmd="trim T R 3.4", text="trim: T R = +3.40 deg (clipped to +-6.9)"), dict(cmd="trim", text="")]
    assert C.seeds_of(rows) == (5.2, 3.4, 6.9)
    assert C.seeds_of([]) == (None, None, None)


def test_mode_parts():
    assert C.mode_parts("cl") == (False, 1.0, None, False)
    assert C.mode_parts("cl_fill")[0] is True
    assert C.mode_parts("cl_c0.5@L")[1] == 0.5
    assert C.mode_parts("frzB")[2] == (6.8, 1.2)
    assert C.mode_parts("olk")[3] is True
    with pytest.raises(ValueError):
        C.mode_parts("c0.5")


def _lib_or_skip():
    if not os.path.exists(C.LIB):
        pytest.skip(f"{C.LIB} missing: make -C firmware/host sil")


def test_the_firmware_kernel_matches_trim_kernel_on_a_walk():
    """Two single supports and their double supports on a made-up roll: the C (sil_trim_*, driven through
    phase_for) and the numpy kernel give the same hip corrections and T."""
    _lib_or_skip()
    fw = C.FwTrim(5.2, 3.4)
    s = K.trim_init((), math.radians(5.2), math.radians(3.4))
    dt = 0.02
    worst = 0.0
    for k in range(400):
        t = k * dt
        u = (t % 4.0) / 4.0                         # a 4 s half cycle; single support over 1-3 s
        stance = 0 if not (1.0 <= u * 4.0 < 3.0) else ("L" if int(t // 4.0) % 2 == 0 else "R")
        w = (u * 4.0 - 1.0) / 2.0
        progress, lowering = min(1.0, w / 0.35), w >= 0.65
        roll = math.radians(3.0 * math.sin(0.9 * t) + (1.5 if stance == "L" else -1.0 if stance == "R" else 0.0))
        hl, hr, hike, tl, tr, state = fw.step(roll, stance, progress, lowering, dt)
        phi = C.phase_for(stance, progress, lowering)
        s, khl, khr = K.trim_step(s, np.float32(roll), np.float32(phi), np.array(True), np.float32(dt))
        worst = max(worst, abs(hl - float(khl)), abs(hr - float(khr)), abs(tl - float(s["T_L"])),
                    abs(tr - float(s["T_R"])))
        if stance and state in (5, 6):
            assert float(fw.err) == pytest.approx(float(s["err"]), abs=2e-4)
    fw.close()
    assert worst < 2e-4                              # tests/test_trim_kernel's tolerance (rad)


def test_split_lag():
    assert C.split_lag("cl") == ("cl", C.ROLL_LAG)
    assert C.split_lag("cl_lag3") == ("cl", 3) and C.split_lag("cl_c0.5@L_lag0") == ("cl_c0.5@L", 0)
    assert C.mode_parts("cl_fill_lag2")[0] is True


def test_frozen_pairs_per_degree_of_held_trim(monkeypatch):
    import stall_split as SS
    monkeypatch.setattr(SS, "add_stall", lambda r: dict(r, stall_fast=r["n"] % 2))
    rows = []
    for i in range(6):
        side = "R" if i % 2 else "L"
        ro = dict(stamp=f"w{i // 3}", n=i, side=side, timing="normal", k=3, shift_t10=0.2, plant="robot", delay="0")
        rows.append(ro)
        rows.append(dict(ro, plant="E", delay="frzA", prev_e_td=1.0, ds_roll_peak=2.0, lean_sim=3.0))
        # B holds T L 1.6 deg higher: the error -0.8, the roll +0.16, the lean +0.32
        rows.append(dict(ro, plant="E", delay="frzB", prev_e_td=0.2, ds_roll_peak=2.16, lean_sim=3.32))
    m = C.frozen_pairs(rows, "E")
    assert m["R prev_e_td"]["n"] == 3 and m["R prev_e_td"]["mean"] == pytest.approx(-0.5)
    assert m["R ds_roll_peak"]["mean"] == pytest.approx(0.1)
    assert m["R ds_roll_peak (stall steps)"]["n"] == 3
    assert m["L lean_sim"]["n"] == 3 and m["L lean_sim"]["mean"] == pytest.approx(0.2)
