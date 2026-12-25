"""The firmware walking reference (firmware/components/walkref, #417) is pinned to sim/walk_ref_analytic.py.

- Its constants header is generated (tools/gen_walkref_params.py) from sim/walk_ref_v6ar_v7.npz and the env's
  residual map: regenerating it gives the committed bytes.
- Its golden traces (firmware/host/vectors/walkref_golden.bin, tools/gen_walkref_golden.py) replay through
  today's Python to the stored outputs bit for bit and branch for branch, so a change to the controller
  leaves the file stale here, not only in the C++ test (firmware/host/test_walkref.cpp asserts the C port
  against the same file).
- The file covers what the record says it covers, and stays small.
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


def test_generator_refuses_an_unimplemented_term(tmp_path):
    """a reference that switches on a term the firmware does not port fails generation"""
    z = dict(np.load(GEN.DEFAULT_NPZ, allow_pickle=False))
    keys = [str(k) for k in z["consts_keys"]]
    vals = np.array(z["consts_vals"], float)
    vals[keys.index("st_k")] = 0.5
    z["consts_vals"] = vals
    bad = tmp_path / "bad.npz"
    np.savez(bad, **z)
    with pytest.raises(SystemExit, match="st_k"):
        GEN.generate(str(bad), GEN.DEFAULT_CFG, 0.15, 0.05)


def test_header_constants_are_the_npz_float32():
    K = WRA.load_consts(GEN.DEFAULT_NPZ)
    text = HEADER.read_text()
    for key, cname, _ in GEN.SCALARS:
        line = next(ln for ln in text.splitlines() if f" {cname} = " in ln)
        v = float(line.split("=")[1].split("f;")[0])
        assert np.float32(v) == np.float32(K[key]), key
    assert "kWzMax = 0.5f" in text                      # v7's turn cap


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
