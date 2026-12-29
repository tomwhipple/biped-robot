"""The committed walk references are pins (AGENTS.md, "Generated files are generated"): a run's config.json names
its reference only as `analyticN`, so sim/walk_ref_v6ar*.npz stays the file its students were trained on when the
body changes a little (a screw length, a cover). A pin is therefore held to today's plant within a tolerance, and to
the controller's parameters exactly. A body outside the tolerance needs a new N, not a re-record of an old one."""
import numpy as np

# the constants make_consts() takes from the plant (walk_ref_analytic.plant_statics, and Tc from z_com): how far
# today's plant may be from the one the file was recorded on
PLANT_TOL = dict(mass=0.025,                               # kg, 1 % of the robot
                 z_com=1e-3, x_trunk=1e-3, x_trunk_stand=1e-3,      # m
                 kappa_x=3e-3, kappa_y=3e-3, Tc=3e-4)      # -, -, s (3e-4 s is 1 mm of z_com)


def assert_pin_is_current(K, Kz):
    """K: the constants today (make_consts() + the version's parameters); Kz: the committed file's"""
    for k, v in Kz.items():
        a, b = np.asarray(K[k], float), np.asarray(v, float)
        if k in PLANT_TOL:
            np.testing.assert_allclose(a, b, rtol=0, atol=PLANT_TOL[k], err_msg=f"{k}: the body moved away from the "
                                       "recorded one; a changed gait is a new analyticN, not a re-record")
        else:
            np.testing.assert_allclose(a, b, rtol=1e-9, atol=1e-12, err_msg=k)


def record_on_the_pins_plant(monkeypatch, W, Kz):
    """`record` run on the body the pin was recorded on: the plant's numbers from the file, all else from the code.
    What it writes is then the committed file bit for bit, whatever the body does."""
    keys = [k for k in PLANT_TOL if k != "Tc"]                  # Tc follows from z_com
    monkeypatch.setattr(W, "plant_statics", lambda P, xml=None: {k: float(Kz[k]) for k in keys})
