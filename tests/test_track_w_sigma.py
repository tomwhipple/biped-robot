"""--track-w-sigma: the width of the yaw-rate tracking kernel exp(-((wz - cmd_w)/sigma)^2).

Default 0.5 rad/s, the literal it replaces, so a run without the flag carries no kwarg and the
reward is bit-exact. 12-11 compass analysis: at 0.5 a half-rate walking turn (0.2 of a 0.4 rad/s
command) earns 85 % of the kernel; at 0.25 it earns 53 %.
"""
import inspect
import math
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
SIM = os.path.join(HERE, "..", "sim")
sys.path.insert(0, os.path.join(SIM, "mjx"))
sys.path.insert(0, SIM)
os.environ.setdefault("JAX_PLATFORMS", "cpu")
os.environ.setdefault("MUJOCO_GL", "disabled")

import walker_env as W  # noqa: E402

ARGS = ["--robot", "--xml", "bimo_biped_v6legs_meas_sole.xml", "--precision", "--mjx-impl", "jax",
        "--family", "loco"]


def _kw(*extra):
    import train_mjx
    return train_mjx.build_env_kw(train_mjx.make_parser().parse_args(ARGS + list(extra)))


def test_default_and_cli():
    from env_mjx import BimoMJXEnv
    for cls in (BimoMJXEnv, W.BimoWalkerEnv):
        assert inspect.signature(cls.__init__).parameters["track_w_sigma"].default == 0.5
    base = _kw()
    assert "track_w_sigma" not in base
    on = _kw("--track-w-sigma", "0.25")
    assert on.pop("track_w_sigma") == 0.25
    assert on == base


def test_kernel_values():
    half = 0.2
    assert math.isclose(math.exp(-(half / 0.5) ** 2), 0.852, abs_tol=1e-3)
    assert math.isclose(math.exp(-(half / 0.25) ** 2), 0.527, abs_tol=1e-3)


def test_no_literal_left():
    """Every yaw-rate kernel reads the attribute; none keeps the 0.5 literal."""
    for f in (os.path.join(SIM, "walker_env.py"), os.path.join(SIM, "mjx", "env_mjx.py")):
        src = open(f).read()
        assert "(wz - cmd_w) / 0.5)" not in src and "(wz_rate - self._cmd[1]) / 0.5)" not in src
        assert "(wz_rate - self._cmd[2]) / 0.5)" not in src
        assert "self.track_w_sigma" in src
