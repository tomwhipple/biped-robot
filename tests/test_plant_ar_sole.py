"""The armed (v9) body on the measured sole: build/v6/sim/bimo_biped_v6ar_meas_sole.xml (2026-12-18, #417).

The nightly walking recipe trains on bimo_biped_v6legs_meas_sole.xml: the legs-only body on the
sole measured 2026-11-04 (gen_plant_v6.measured_sole: mu 0.5, torsional 0, pad priority, "flat"
pads). The armed plant bimo_biped_v6ar_meas.xml still has the drawn edge pads (mu 1, torsion
0.02: ~0.66 N m of yaw grip the robot does not have). A walking run on the full robot should
change the body and not the sole, so this plant is v6ar_meas with the same pads. Pinned here:

  1. GENERATED: the file is what build_v6_inertia writes (make plant).
  2. ONE VARIABLE: it differs from v6ar_meas only in the pads (pos, friction, priority).
  3. THE SOLE IS THE LEGS RECIPE'S: its pads match v6legs_meas_sole's pad for pad (relative to
     the foot body: same positions, sizes, friction, priority).
"""
import os
import sys

import numpy as np

import paths  # noqa: E402  (the repo root is on sys.path via tests/conftest.py)

HERE = os.path.dirname(os.path.abspath(__file__))
SIM = os.path.join(HERE, "..", "sim")
for _p in (SIM, os.path.join(SIM, "mjx")):
    sys.path.insert(0, _p)
os.environ.setdefault("MUJOCO_GL", "disabled")

import mujoco  # noqa: E402

AR_MEAS = paths.v6_plant("bimo_biped_v6ar_meas.xml")
AR_SOLE = paths.v6_plant("bimo_biped_v6ar_meas_sole.xml")
LEGS_SOLE = paths.v6_plant("bimo_biped_v6legs_meas_sole.xml")


def _pads(m):
    return [g for g in range(m.ngeom) if "_pad_" in (m.geom(g).name or "")]


def test_ar_sole_plant_is_generated():
    import build_v6_inertia as BI
    with open(AR_SOLE) as f:
        assert f.read() == BI.committed_ar_meas_sole_xml(), \
            "build/v6/sim/bimo_biped_v6ar_meas_sole.xml is stale: run make plant " \
            "(sim/build_v6_inertia.py --measured-stops --measured-sole --write)"


def test_only_the_pads_differ_from_v6ar_meas():
    a, b = mujoco.MjModel.from_xml_path(AR_MEAS), mujoco.MjModel.from_xml_path(AR_SOLE)
    assert (a.nbody, a.njnt, a.nu, a.ngeom) == (b.nbody, b.njnt, b.nu, b.ngeom)
    for f in ("body_mass", "body_ipos", "body_inertia", "body_pos", "jnt_range", "actuator_ctrlrange"):
        np.testing.assert_array_equal(getattr(a, f), getattr(b, f), err_msg=f)
    pads = set(_pads(b))
    assert len(pads) == 16
    for g in range(a.ngeom):
        if g in pads:
            continue
        assert a.geom(g).name == b.geom(g).name
        for f in ("geom_pos", "geom_size", "geom_friction", "geom_priority", "geom_contype", "geom_conaffinity"):
            np.testing.assert_array_equal(getattr(a, f)[g], getattr(b, f)[g], err_msg=f"{f} {a.geom(g).name}")


def test_pads_are_the_legs_recipes():
    b, legs = mujoco.MjModel.from_xml_path(AR_SOLE), mujoco.MjModel.from_xml_path(LEGS_SOLE)
    pb = {b.geom(g).name: g for g in _pads(b)}
    pl = {legs.geom(g).name: g for g in _pads(legs)}
    assert set(pb) == set(pl)
    for n, g in pb.items():
        h = pl[n]
        assert b.body(b.geom_bodyid[g]).name == legs.body(legs.geom_bodyid[h]).name
        for f in ("geom_pos", "geom_size", "geom_friction", "geom_priority"):
            np.testing.assert_allclose(getattr(b, f)[g], getattr(legs, f)[h], atol=1e-9, err_msg=f"{f} {n}")
    g = next(iter(pb.values()))
    np.testing.assert_allclose(b.geom_friction[g], [0.5, 0.0, 0.001])
    assert b.geom_priority[g] == 1
