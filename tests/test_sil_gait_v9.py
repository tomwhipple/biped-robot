"""The track gait's simulator on the full v9 body (#362; experiments/roll-balance/sil_gait.py `body=`, track_gait_v9.py):
the armed plant builds with its arms folded and without the legs-only bench robot's torso numbers, the legs-only path is
the one it was, the robustness set's terms do what they say, and the record's two headline cells come out."""
import math
import os
import sys

import numpy as np
import pytest

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(ROOT, "experiments", "roll-balance"))
os.environ.setdefault("JAX_PLATFORMS", "cpu")
os.environ.setdefault("MUJOCO_GL", "disabled")

import sil_gait as G  # noqa: E402
import track_gait_v9 as V  # noqa: E402

HELD = {"neck_yaw": 0.0, "L_shoulder": -15.0, "L_elbow": -95.0, "R_shoulder": -15.0, "R_elbow": -95.0}
# the record's setting (docs/design-v6/2026-12-30-track-gait-v9.md), the march at T 4
MARCH = dict(T=4.0, dir="march", steps=2, amp=(0.75, 0.75), seed=(3.0, 3.0), ff=(3.0, 3.0), h=0.012, shift_s=2.0,
             settle=0.3, raise_s=1.5, ss_s=2.2, lower_s=0.5)


@pytest.fixture(scope="module")
def nominal():
    return G.build_plant(V.SAG, 2, "v9")


def test_the_v9_body_is_the_armed_plant_with_its_arms_folded(nominal):
    assert nominal.model.nu == 17
    q = {n: math.degrees(nominal.data.qpos[nominal.model.jnt_qposadr[nominal.model.joint(n).id]]) for n in HELD}
    for n, want in HELD.items():
        assert q[n] == pytest.approx(want, abs=3.0), n
    legs = G.build_plant("hi", 2)
    assert legs.model.nu == 12
    # 2.50 against 1.51 kg: the torso, head and arms are in the plant, not the bench robot's fitted torso
    assert float(nominal.model.body_mass.sum()) > float(legs.model.body_mass.sum()) + 0.8


def test_the_legs_only_path_is_called_as_before(monkeypatch):
    seen = []
    monkeypatch.setattr(G.TB.SR, "build", lambda *a, **k: seen.append((a, k)) or ("x", "env"))
    assert G.build_plant("hard", 9) == "env"
    assert seen == [((G.PLANTS["hard"], 9), {})]          # no plant file, no terms added
    G.build_plant("lo", 9, "v9")
    (spec, _), kw = seen[1]
    assert spec.startswith("grade+zoff_La=0,play_L_hip=4") and kw["xml"].endswith("bimo_biped_v6ar_meas_sole.xml")


def test_the_robustness_terms(nominal):
    b = nominal._torso_bid
    e = G.build_plant(V.SAG + ",com_x=0.015,mu=0.3,zoff_L_hip_roll=2", 2, "v9")
    assert e.model.body_ipos[b][0] - nominal.model.body_ipos[b][0] == pytest.approx(0.015)
    assert e.model.body_ipos[b][1] == pytest.approx(nominal.model.body_ipos[b][1])
    soles = [g for g in np.ravel(e._sole_gids)]
    assert e.model.geom_friction[soles, 0] == pytest.approx(0.3)
    d = np.degrees(e._zero_off - (0 if nominal._zero_off is None else nominal._zero_off))
    i = e._servo_names.index("L_hip_roll")
    assert d[i] == pytest.approx(2.0) and np.abs(np.delete(d, i)).max() < 1e-9


def test_the_robustness_set_covers_what_was_asked():
    r = V.ROBUST
    assert len(r) == 34
    assert {"nominal", "play", "inset", "torso -25%", "torso +25%", "CoM 15 left", "CoM 15 right", "CoM 15 fwd",
            "CoM 15 back", "sag 1.5/9.6", "sag 9.6/1.5", "mu 0.3", "mu 0.8", "zero L_hip_roll -2"} <= set(r)


def _cell(**kw):
    if not os.path.exists(G.LIB):
        pytest.skip("libctrl_sil.so not built (make sil)")
    r = V.cell(dict(MARCH, plant=V.SAG, body="v9", **kw))
    assert r["verdict"] != "error", r.get("error")
    return r


def test_the_recorded_march_stands_and_the_legs_only_sway_falls_outward():
    ok = _cell()
    assert ok["verdict"] == "ok" and ok["out"] > 4.0 and ok["in"] > 0.5 and ok["clear"] > 5.0
    old = _cell(amp=(1.3, 1.3), ff=(2.0, 2.0))            # the November values, on this body
    assert old["verdict"] == "fell" and old["out"] < 0.0
