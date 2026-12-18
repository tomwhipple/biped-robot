"""The shoulder's servo tick window (issue #417, 2026-12-18).

The forward get-up (sim/getup_ref_analytic.py fwd_getup) drives the shoulder
to 255 deg. The shoulder range is -20..270 (cad/v6/dimensions_v6.py ARM_ROM)
and its horn is indexed so the servo's mid tick 2048 sits at 125 deg
(ARM_SERVO_CENTER): an STS servo in position mode reaches only +-180 deg
about its mid tick. walker_env and env_mjx model that window per joint
(_TICK_CENTER_DEG): c + quant(rad - c). Every joint with c == 0 must keep the
old arithmetic bit for bit -- the legs-only walking policies, their golden
vectors and the SIL parity tests depend on it.
"""
import math
import os
import paths  # noqa: E402  (the repo root is on sys.path via tests/conftest.py)
import sys

import numpy as np
import pytest

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, "..", "sim", "mjx"))
sys.path.insert(0, os.path.join(HERE, "..", "sim"))
sys.path.insert(0, os.path.join(HERE, "..", "cad", "v6"))
os.environ.setdefault("JAX_PLATFORMS", "cpu")
os.environ.setdefault("MUJOCO_GL", "disabled")

import mujoco  # noqa: E402

AR = paths.v6_plant("bimo_biped_v6ar.xml")
AR_MEAS = paths.v6_plant("bimo_biped_v6ar_meas.xml")
LEGS = paths.v6_plant("bimo_biped_v6legs.xml")
Q = 2.0 * math.pi / 4096


def _walker(xml=AR):
    from walker_env import BimoWalkerEnv
    return BimoWalkerEnv(xml_path=xml, actuator_model="sts3215", domain_rand=False,
                         latency_ms=0.0, backlash_deg=0.0, quantize_ticks=True)


def _old_quant(rad, dr=1.0):
    """walker_env._quant_angle before the tick centre, verbatim"""
    ticks = np.clip(2048 + np.rint(np.asarray(rad, dtype=np.float64) / Q * dr), 0.0, 4095.0)
    return (ticks - 2048) * Q * dr


def _sh(env):
    return [i for i, n in enumerate(env._servo_names) if n.endswith("_shoulder")]


def test_design_constants_agree():
    import dimensions_v6 as V
    from walker_env import _TICK_CENTER_DEG
    from env_mjx import _TICK_CENTER_DEG as MJX_CENTER
    assert V.ARM_ROM["shoulder"] == (-20.0, 270.0) == V.ARM_ROM_SIM["shoulder"]
    assert V.ARM_SERVO_CENTER["shoulder"] == _TICK_CENTER_DEG["shoulder"] == MJX_CENTER["shoulder"] == 125.0
    lo, hi = V.ARM_ROM["shoulder"]
    assert hi - lo == 290.0                                    # the old span, shifted
    c = V.ARM_SERVO_CENTER["shoulder"]
    assert c - 180.0 < lo and hi < c + 180.0                   # the range fits the window


def test_cpu_255_passes_unclamped():
    """(i) a 255 deg shoulder goal goes through _quant_angle unclamped and
    comes back within half a tick; so does the whole range"""
    env = _walker()
    sh = _sh(env)
    assert len(sh) == 2
    c = env._tick_ctr[sh]
    assert np.all(np.abs(c - math.radians(125.0)) <= 0.5 * Q)
    assert np.all(np.abs(c / Q - np.rint(c / Q)) < 1e-9)      # a whole number of ticks
    for deg in (-20.0, 0.0, 125.0, 180.0, 200.0, 255.0, 270.0):
        q = np.array(env._sdefault, dtype=np.float64)
        q[sh] = math.radians(deg)
        out = env._quant_angle(q)
        assert np.all(np.abs(out[sh] - q[sh]) <= 0.5 * Q + 1e-12), deg
    # the stock nominal window would have clamped it at +179.9
    assert _old_quant(math.radians(255.0)) < math.radians(180.0)
    # the observation level (policy joints) carries the same centre
    assert np.array_equal(env._tick_ctr_p, env._p(env._tick_ctr))


def test_cpu_window_edges():
    """the window is 2048 ticks either side of the centre: -55..+305 deg"""
    env = _walker()
    sh = _sh(env)
    c = float(env._tick_ctr[sh[0]])
    q = np.array(env._sdefault, dtype=np.float64)
    q[sh] = math.radians(330.0)
    assert np.allclose(env._quant_angle(q)[sh], c + 2047 * Q)
    q[sh] = math.radians(-80.0)
    assert np.allclose(env._quant_angle(q)[sh], c - 2048 * Q)


def test_zero_centre_joints_bit_identical():
    """(ii) every joint whose centre is 0 quantizes bit for bit as before --
    on the armed plant (mixed centres) and on the legs-only plant (no centre)"""
    rad = np.linspace(-3.4, 3.4, 200001)
    rad = np.concatenate([rad, -rad, [0.0, -0.0, math.pi, -math.pi],
                          (np.arange(-2048, 2048) + 0.5) * Q])    # every half-tick tie
    for xml in (AR, LEGS):
        env = _walker(xml)
        zero = np.flatnonzero(env._tick_ctr == 0.0)
        assert len(zero) >= 12
        if xml == LEGS:
            assert not np.any(env._tick_ctr)
        n = env._n_servo
        for j in zero[:4].tolist() + zero[-2:].tolist():
            x = np.tile(np.asarray(env._sdefault, np.float64), (len(rad), 1))
            x[:, j] = rad
            got = env._quant_angle(x)[:, j]
            want = _old_quant(rad)
            assert got.tobytes() == want.tobytes(), env._servo_names[j]
        # and the observation level, through the policy joints' arrays
        x = np.tile(rad[:, None], (1, env._nq_act))[:5000]
        zp = env._tick_ctr_p == 0.0
        got = env._quant_angle(x, env._tick_dir_p, env._tick_ctr_p)[:, zp]
        assert got.tobytes() == _old_quant(x)[:, zp].tobytes()
        assert n == len(env._servo_names)


def test_cpu_mjx_parity():
    """(iii) walker_env and env_mjx quantize the same vector to the same ticks
    (JAX on the CPU, jitted), shoulders at -20, 125, 255, 270 included"""
    import jax
    import jax.numpy as jp
    from env_mjx import BimoMJXEnv
    w = _walker()
    m = BimoMJXEnv(xml_path=AR, domain_rand=False, quantize_ticks=True, latency_ms=0.0, backlash_deg=0.0)
    assert m._servo_names == w._servo_names
    assert m._tick_ctr_on
    np.testing.assert_allclose(np.asarray(m._tick_ctr), w._tick_ctr, atol=1e-6)
    sh = _sh(w)
    rng = np.random.default_rng(0)
    rows = []
    for deg in (-20.0, 125.0, 255.0, 270.0, 0.0, 200.0):
        q = np.asarray(w._sdefault, np.float64) + rng.uniform(-0.3, 0.3, w._n_servo)
        q[sh] = math.radians(deg)
        rows.append(q)
    X = np.stack(rows)
    f = jax.jit(m._quant_angle)
    for x in X:
        cpu = w._quant_angle(x)
        mjx = np.asarray(f(jp.asarray(x, dtype=jp.float32)), np.float64)
        # same tick (float32 vs float64 rounding of the same integer tick)
        assert np.array_equal(np.rint((cpu - w._tick_ctr) / Q), np.rint((mjx - w._tick_ctr) / Q))
        np.testing.assert_allclose(mjx, cpu, atol=1e-5)
    np.testing.assert_allclose(w._quant_angle(X)[:, sh], np.radians([[-20.0] * 2, [125.0] * 2, [255.0] * 2,
                                                                      [270.0] * 2, [0.0] * 2, [200.0] * 2]),
                               atol=0.5 * Q + 1e-12)
    # the observation path (policy joints)
    fp = jax.jit(lambda x: m._quant_angle(x, m._tick_dir_p, m._tick_ctr_p))
    xp = X[:, w._pi]
    np.testing.assert_allclose(np.asarray(jax.vmap(fp)(jp.asarray(xp, jp.float32))),
                               w._quant_angle(xp, w._tick_dir_p, w._tick_ctr_p), atol=1e-5)


def test_mjx_legs_plant_traces_old_expression():
    from env_mjx import BimoMJXEnv
    m = BimoMJXEnv(xml_path=LEGS, domain_rand=False, quantize_ticks=True, latency_ms=0.0, backlash_deg=0.0)
    assert not m._tick_ctr_on


@pytest.mark.parametrize("xml", [AR, AR_MEAS], ids=["v6ar", "v6ar_meas"])
def test_plant_shoulder_range(xml):
    """(iv) the generated plants' shoulder joint range AND ctrlrange are -20..270"""
    m = mujoco.MjModel.from_xml_path(xml)
    for side in "LR":
        j = m.joint(f"{side}_shoulder")
        np.testing.assert_allclose(np.degrees(j.range), (-20.0, 270.0), atol=1e-6)
        a = m.actuator(f"{side}_shoulder")
        assert m.actuator_ctrllimited[a.id]
        np.testing.assert_allclose(np.degrees(a.ctrlrange), (-20.0, 270.0), atol=1e-6)
