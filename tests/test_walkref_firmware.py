"""The firmware walking reference (firmware/components/walkref, #417) is pinned to sim/walk_ref_analytic.py.

- Its constants header is generated (tools/gen_walkref_params.py) from sim/walk_ref_v6ar_v9.npz and the env's
  residual map: regenerating it gives the committed bytes.
- Its golden traces (firmware/host/vectors/walkref_golden.bin for analytic7, walkref_golden_v9.bin for
  analytic9 with the range sensor; tools/gen_walkref_golden.py) replay through today's Python to the stored
  outputs bit for bit and branch for branch, so a change to the controller leaves a file stale here, not only
  in the C++ test (firmware/host/test_walkref.cpp asserts the C port against the same files).
- The firmware runs one parameter set (v9) and is v7 with the range at its no-return value: the Python v9 on
  the v7 file's inputs with every reading at 2.0 m, absent, or anywhere at or above the trigger distance gives
  the v7 file's outputs bit for bit.
- The files cover what the record says they cover, and stay small.
docs/design-v6/2026-12-24-walk-ref-firmware.md."""
import importlib.util
import math
import sys
from pathlib import Path

import numpy as np
import pytest

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT / "sim"))
sys.path.insert(0, str(ROOT))

import walk_ref_analytic as WRA  # noqa: E402

HEADER = ROOT / "firmware" / "components" / "walkref" / "include" / "walkref" / "params.h"
GOLDEN = ROOT / "firmware" / "host" / "vectors" / "walkref_golden.bin"
GOLDEN9 = ROOT / "firmware" / "host" / "vectors" / "walkref_golden_v9.bin"


def _tool(name):
    spec = importlib.util.spec_from_file_location(name, ROOT / "tools" / f"{name}.py")
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod


GEN = _tool("gen_walkref_params")
GOLD = _tool("gen_walkref_golden")


def test_params_header_regenerates_byte_identical():
    text = GEN.generate(GEN.DEFAULT_NPZ, GEN.DEFAULT_CFG, 0.15, 0.05)
    assert text == HEADER.read_text(), "walkref/params.h is stale: run tools/gen_walkref_params.py"


def _npz_with(tmp_path, key, value):
    z = dict(np.load(GEN.DEFAULT_NPZ, allow_pickle=False))
    keys = [str(k) for k in z["consts_keys"]]
    vals = np.array(z["consts_vals"], float)
    vals[keys.index(key)] = value
    z["consts_vals"] = vals
    bad = tmp_path / "bad.npz"
    np.savez(bad, **z)
    return str(bad)


@pytest.mark.parametrize("key,value", [("st_k", 0.5), ("rg_side", 1.0), ("rg_clear", 0.5), ("rg_tlift", 0.5),
                                       ("rg_slow", 0.6)])
def test_generator_refuses_an_unimplemented_term(tmp_path, key, value):
    """a reference that switches on a term the firmware does not port fails generation"""
    with pytest.raises(SystemExit, match=key):
        GEN.generate(_npz_with(tmp_path, key, value), GEN.DEFAULT_CFG, 0.15, 0.05)


def test_generator_refuses_a_v9_whose_v7_constants_moved(tmp_path):
    """the sensor-less firmware is analytic7 only while every v7 constant is v7's"""
    with pytest.raises(SystemExit, match="ad_thr"):
        GEN.generate(_npz_with(tmp_path, "ad_thr", 0.007), GEN.DEFAULT_CFG, 0.15, 0.05)


def test_header_constants_are_the_npz_float32():
    K = WRA.load_consts(GEN.DEFAULT_NPZ)
    assert K.get("v9") and GEN.DEFAULT_NPZ == WRA.WALK_REF_V9
    text = HEADER.read_text()
    for key, cname, _ in GEN.SCALARS:
        line = next(ln for ln in text.splitlines() if f" {cname} = " in ln)
        v = float(line.split("=")[1].split("f;")[0])
        assert np.float32(v) == np.float32(K[key]), key
    for key, cname in GEN.DOUBLES:
        line = next(ln for ln in text.splitlines() if f" double {cname} = " in ln)
        assert float(line.split("=")[1].split(";")[0]) == K[key], key
    assert "kWzMax = 0.5f" in text                      # v7's turn cap
    assert "kRgX = 0.25f" in text and "kRangeMax = 2.0f" in text     # v9's trigger, the no-return reading


def test_golden_rederives_from_todays_python():
    g = GOLD.read(str(GOLDEN))
    K = WRA.load_consts(WRA.WALK_REF_V7)
    K["stand_band"] = 0.05
    assert g["dt"] == 0.02
    for e in g["episodes"]:
        q, s = GOLD.replay(K, e["inp"], g["dt"], float(e["freq"]))
        s_prev = np.vstack([WRA.wref_init(n=WRA.wref_n(K))[None], s[:-1]])
        np.testing.assert_array_equal(q.astype(np.float32), e["q"], err_msg=e["name"])
        np.testing.assert_array_equal(GOLD.flags_of(K, e["inp"], s_prev, s, g["dt"]), e["flags"],
                                      err_msg=e["name"])
        if e["has_action"]:
            # the residual map with the header's scales and range (the recorder checked the formula against
            # the env's own _action_to_ctrl: 0 difference on every tick)
            tgt = GOLD.combine(q, e["act"], _header_array("kResScale"), _header_array("kLo").astype(float),
                               _header_array("kHi").astype(float))
            np.testing.assert_allclose(tgt, e["tgt"], rtol=0, atol=1e-6, err_msg=e["name"])


def _header_array(cname):
    text = HEADER.read_text()
    line = next(ln for ln in text.splitlines() if f" {cname}[12] = " in ln)
    body = line.split("{")[1].split("}")[0]
    return np.array([float(x.strip().rstrip("f")) for x in body.split(",")], np.float32)


def test_golden_covers_the_scenarios_and_is_small():
    assert GOLDEN.stat().st_size < 1_000_000
    g = GOLD.read(str(GOLDEN))
    by = {e["name"]: e for e in g["episodes"]}
    trig, react, cal, walking, swing_l = 1 << 3, 1 << 4, 1 << 6, 1 << 2, 1 << 7
    # a wall reaction, under the zero action and the policy
    for n in ("z_wander_touch", "p_wander_touch"):
        f = by[n]["flags"]
        assert np.count_nonzero(f & trig) >= 1 and np.count_nonzero(f & react) > 50, n
        assert by[n]["diag"][:, 0].max() == 1.0
    # the stand calibration active and, on the high-rock draw, a large estimate
    for n in ("z_rock4", "p_rock4"):
        assert np.count_nonzero(by[n]["flags"] & cal) >= 30
        assert abs(by[n]["diag"][:, 2]).max() > math.radians(3.0), n
    # start -> walk -> stop: walking, then standing again
    f = by["z_start_walk_stop_012"]["flags"]
    assert np.count_nonzero(f & walking) > 100 and not (f[-1] & walking)
    assert np.count_nonzero(f & swing_l) > 50
    # the faster command saturates at vx_max, the turn at wz_max (0.5)
    assert by["p_walk_024"]["inp"][:, 0].max() == np.float32(0.24)
    assert by["p_turn_cap"]["inp"][:, 2].max() == np.float32(0.6)
    assert by["p_sidestep_L"]["inp"][:, 1].max() == np.float32(0.08)
    assert all(by[n]["has_action"] for n in by if n.startswith("p_"))


# --------------------------------------------------------------------------- v9 (the range sensor)
def _replay9_on_v7_inputs(e, dt, readings):
    """the v9 Python on a v7 episode's inputs with the given reading per tick (None: rng absent)"""
    K9 = GOLD.load_k9()
    s = WRA.wref_init(n=WRA.wref_n(K9))
    qs, ss = [], []
    for row, r in zip(e["inp"].astype(np.float64), readings):
        s, q = WRA.wref_step(K9, s, row[0:3], float(row[3]), float(e["freq"]), row[4:7], row[7:10], dt, True,
                             arm=np.array([row[10], row[11], 0.0, 0.0]), legerr=row[12:18],
                             rng=None if r is None else np.array([r]))
        qs.append(q)
        ss.append(s)
    return np.array(qs), np.array(ss)


@pytest.mark.parametrize("mode", ["max", "absent", "inert"])
def test_v9_without_a_near_reading_is_the_v7_file(mode):
    """the firmware's one parameter set: v9 with no return (2.0 m), no reading at all, or any reading >= rg_x
    reproduces every v7 golden episode bit for bit (targets, the 29 v7 state floats, the flags), and the v9
    source float stays 0"""
    g = GOLD.read(str(GOLDEN))
    K7 = WRA.load_consts(WRA.WALK_REF_V7)
    K7["stand_band"] = 0.05
    K9 = GOLD.load_k9()
    rng = np.random.default_rng(417)
    for e in g["episodes"]:
        n = len(e["inp"])
        if mode == "max":
            rd = [2.0] * n
        elif mode == "absent":
            rd = [None] * n
        else:
            rd = list(rng.uniform(K9["rg_x"], 2.0, n).astype(np.float32).astype(float))
            rd[0] = K9["rg_x"]                                   # the boundary itself is not a trigger
        q, s = _replay9_on_v7_inputs(e, g["dt"], rd)
        np.testing.assert_array_equal(q.astype(np.float32), e["q"], err_msg=e["name"])
        q7, s7 = GOLD.replay(K7, e["inp"], g["dt"], float(e["freq"]))
        np.testing.assert_array_equal(q, q7, err_msg=e["name"])
        np.testing.assert_array_equal(s[:, :29], s7, err_msg=e["name"])
        assert not s[:, GOLD.V9_KIND].any()


def test_golden_v9_rederives_from_todays_python():
    g = GOLD.read(str(GOLDEN9))
    assert g["magic"] == GOLD.MAGIC9 and g["dt"] == 0.02
    K = GOLD.load_k9()
    for e in g["episodes"]:
        q, s, rt = GOLD.replay9(K, e["inp"], g["dt"], float(e["freq"]))
        s_prev = np.vstack([WRA.wref_init(n=WRA.wref_n(K))[None], s[:-1]])
        np.testing.assert_array_equal(q.astype(np.float32), e["q"], err_msg=e["name"])
        np.testing.assert_array_equal(GOLD.flags_of(K, e["inp"], s_prev, s, g["dt"], rtrig=rt), e["flags"],
                                      err_msg=e["name"])
        if e["has_action"]:
            tgt = GOLD.combine(q, e["act"], _header_array("kResScale"), _header_array("kLo").astype(float),
                               _header_array("kHi").astype(float))
            np.testing.assert_allclose(tgt, e["tgt"], rtol=0, atol=1e-6, err_msg=e["name"])


def test_golden_v9_covers_the_scenarios_and_is_small():
    """head-on and angled range-triggered reactions, an arm touch before any range trigger, sensor dropout
    ticks, the sensor absent; an arm touch overriding a running range reaction; under 1.5 MB with the v7 file"""
    assert GOLDEN.stat().st_size + GOLDEN9.stat().st_size < 1_500_000
    g = GOLD.read(str(GOLDEN9))
    by = {e["name"]: e for e in g["episodes"]}
    TRIG, REACT, RTRIG, RKIND, BACK = 1 << 3, 1 << 4, 1 << 9, 1 << 10, 1 << 11

    def on(f, bit):
        return (f & bit) != 0

    def first(f):
        i = np.flatnonzero(f & TRIG)
        return None if not len(i) else ("range" if f[i[0]] & RTRIG else "arm")

    for n in ("z9_wall_head", "p9_wall_head", "p9_wall_angle", "z9_wall_dropout"):
        f = by[n]["flags"]
        assert first(f) == "range", n
        assert np.count_nonzero(on(f, RKIND) & on(f, BACK)) >= 15, n          # a 0.3 s range back-off
        assert by[n]["diag"][:, 0].max() == 1.0, n
        rd = by[n]["inp"][:, 18]
        assert rd[on(f, RTRIG)].max() < np.float32(0.25), n
    # the angled approach: an arm touch while a range reaction runs takes it over
    f = by["p9_wall_angle"]["flags"]
    running_range = np.r_[False, on(f[:-1], RKIND) & on(f[:-1], REACT)]
    over = on(f, TRIG) & ~on(f, RTRIG) & running_range
    assert np.count_nonzero(over) >= 1
    assert not np.any(on(f, RKIND)[over])
    # the arm path with the sensor on: the first trigger is a touch, with readings arriving
    f = by["p9_wander_arm_first"]["flags"]
    assert first(f) == "arm"
    assert np.count_nonzero(by["p9_wander_arm_first"]["inp"][:, 18] < 2.0) > 500
    # dropout ticks: many no-return readings, the trigger still fires on a valid one
    rd = by["z9_wall_dropout"]["inp"][:, 18]
    assert np.count_nonzero(rd == np.float32(2.0)) >= 50
    # the sensor absent: every reading 2.0, the arm path alone
    e = by["p9_wall_absent"]
    assert np.all(e["inp"][:, 18] == np.float32(2.0))
    assert first(e["flags"]) == "arm" and not np.any(e["flags"] & (RTRIG | RKIND))
    assert all(by[n]["has_action"] for n in by if n.startswith("p9_"))
    assert any(not by[n]["has_action"] for n in by)
