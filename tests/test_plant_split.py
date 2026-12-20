"""The mass-split plant: build/v6/sim/bimo_biped_v6legs_meas_sole_split.xml (2026-11-29, #364).

Run:  .venv/bin/python -m pytest tests/test_plant_split.py -q

Only the whole robot was weighed (1621 g with its pack, 2026-11-10; 1538 g without, 2026-11-01). The
split plant is the measured-sole plant with build_v6_inertia's best-estimate split (bodies(split=True)):
the fasteners and servo leads at their bodies, the torso's wiring as built, the pack in its bay, and
the PETG prints scaled so the whole weighs 1621 g. docs/design-v6/2026-11-29-mass-split.md.

What this file pins:

  1. GENERATED: the file is what the generator writes; the option is off by default (the other
     plants' own tests pin that they did not move).
  2. ONE VARIABLE: the split plant differs from the measured-sole plant only in the bodies'
     inertials (mass, CoM, inertia): same joints, actuators, geoms, contacts.
  3. THE SPLIT: the record's numbers -- 1621 g, the torso, one leg from the yaw carrier down, one
     foot -- mirrored legs, and 1538 g without the pack.
  4. THE GATE: gate_common's SPLIT torso term is the XML's torso.
"""
import os
import sys

import numpy as np
import pytest

import paths  # noqa: E402  (the repo root is on sys.path via tests/conftest.py)

HERE = os.path.dirname(os.path.abspath(__file__))
SIM = os.path.join(HERE, "..", "sim")
sys.path.insert(0, SIM)
os.environ.setdefault("JAX_PLATFORMS", "cpu")
os.environ.setdefault("MUJOCO_GL", "disabled")

import mujoco  # noqa: E402

SOLE = paths.v6_plant("bimo_biped_v6legs_meas_sole.xml")
SPLIT = paths.v6_plant("bimo_biped_v6legs_meas_sole_split.xml")
LEG = ("hip_yaw", "hip", "thigh", "shin", "ankle_blk", "foot")


def _m(path):
    return mujoco.MjModel.from_xml_path(path)


def _g(m, body):
    return 1e3 * float(m.body(body).mass[0])


# -- 1. generated ---------------------------------------------------------------------------
def test_split_plant_is_generated():
    import build_v6_inertia as BI
    with open(SPLIT) as f:
        assert f.read() == BI.committed_split_xml(), \
            "build/v6/sim/bimo_biped_v6legs_meas_sole_split.xml is stale: run make plant " \
            "(sim/build_v6_inertia.py --measured-stops --measured-sole --asbuilt-legs --mass-split --write)"


def test_split_is_opt_in_and_legs_only():
    import build_v6_inertia as BI
    from gen_plant_v6 import DesignParams
    import inspect
    assert inspect.signature(BI.bodies).parameters["split"].default is False
    assert inspect.signature(BI.plant_xml).parameters["split"].default is False
    with pytest.raises(ValueError):
        BI.bodies(BI.asdrawn(DesignParams()), split=True, print_scale=1.0)


# -- 2. one variable ------------------------------------------------------------------------
def test_only_the_inertials_differ():
    a, b = _m(SOLE), _m(SPLIT)
    assert (a.nbody, a.njnt, a.nu, a.ngeom, a.nq) == (b.nbody, b.njnt, b.nu, b.ngeom, b.nq)
    for f in ("body_pos", "body_quat", "jnt_range", "jnt_axis", "dof_frictionloss", "dof_damping",
              "dof_armature", "actuator_ctrlrange", "actuator_gainprm", "actuator_biasprm",
              "geom_pos", "geom_size", "geom_friction", "geom_priority", "geom_contype",
              "geom_conaffinity", "geom_solref", "geom_solimp"):
        np.testing.assert_array_equal(getattr(a, f), getattr(b, f), err_msg=f)
    assert not np.array_equal(a.body_mass, b.body_mass)


# -- 3. the split ---------------------------------------------------------------------------
def test_the_split():
    import build_v6_inertia as BI
    m = _m(SPLIT)
    assert 1e3 * sum(m.body_mass) == pytest.approx(BI.SPLIT_TOTAL_G, abs=0.5)
    assert 1e3 * sum(m.body_mass) - BI.SPLIT_PACK_G == pytest.approx(1538.0, abs=0.5)   # 2026-11-01, no pack
    # the record's table (docs/design-v6/2026-11-29-mass-split.md)
    assert _g(m, "torso") == pytest.approx(505.1, abs=0.1)
    for side in "LR":
        assert sum(_g(m, f"{side}_{b}") for b in LEG) == pytest.approx(558.0, abs=0.1)
        assert _g(m, f"{side}_foot") == pytest.approx(136.1, abs=0.1)
    for b in LEG:     # the same parts both sides (the feet a mirrored pair)
        assert m.body(f"L_{b}").mass[0] == pytest.approx(m.body(f"R_{b}").mass[0])
    # the measured-sole plant's legs are the lighter: the split moves mass from the torso to the legs
    s = _m(SOLE)
    assert _g(s, "torso") + 83.0 > _g(m, "torso")
    assert sum(_g(m, f"L_{b}") for b in LEG) > sum(_g(s, f"L_{b}") for b in LEG) + 25.0


def test_print_scale_and_extras():
    import build_v6_inertia as BI
    from gen_plant_v6 import measured_sole, measured_stops
    k = BI.split_print_scale(measured_sole(measured_stops(BI.asbuilt_legs())))
    assert k == pytest.approx(0.9633, abs=1e-4)      # PETG at 0.867 of solid instead of 0.90
    leg = sum(BI.split_extras_g(b) for b in LEG)
    assert leg == pytest.approx(38.0, abs=0.05)       # fasteners 29.0 + leads 9.0 g per leg
    assert BI.split_extras_g("torso") == pytest.approx(5.72, abs=0.01)


# -- 4. the gate ----------------------------------------------------------------------------
def test_gate_split_torso_is_the_xml_torso():
    sys.path.insert(0, os.path.join(HERE, "..", "experiments", "policy", "weight-transfer-gate"))
    import gate_common as GC
    assert GC.SPLIT_XML_NAME == os.path.basename(SPLIT)
    assert GC.SPLIT_TORSO_KG == pytest.approx(float(_m(SPLIT).body("torso").mass[0]), abs=5e-5)
