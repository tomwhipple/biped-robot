"""The get-up's bus-current figures (sim/getup_current.py, #417): the window figures on made-up traces,
the keyframe and joint attribution, the supply terms, and that recording leaves the rollout alone."""
import os
import sys

import numpy as np
import pytest

HERE = os.path.dirname(os.path.abspath(__file__))
SIM = os.path.join(HERE, "..", "sim")
sys.path.insert(0, os.path.join(SIM, "mjx"))
sys.path.insert(0, SIM)
os.environ.setdefault("JAX_PLATFORMS", "cpu")
os.environ.setdefault("MUJOCO_GL", "disabled")

import current_budget as CB  # noqa: E402
import getup_current as GC  # noqa: E402


def test_bus_figures_on_a_step():
    bus = np.full(500, 2.0)          # 10 s at 50 Hz
    bus[100:130] = 11.0              # 0.6 s
    bus[300:305] = 16.0              # 0.1 s
    r = GC.bus_figures(bus, 0.02, bus_sub=[17.0, 1.0])
    assert r["peak"] == 16.0 and r["peak_sub"] == 17.0
    assert r["w100ms"] == pytest.approx(16.0)
    assert r["w1s"] == pytest.approx((30 * 11 + 20 * 2) / 50)
    assert r["held500ms"] == 11.0    # the 0.1 s spike does not hold, the 0.6 s step does
    assert r["run5"] == pytest.approx(0.6) and r["over5"] == pytest.approx(0.7)
    assert r["run12"] == pytest.approx(0.1) and r["run15"] == pytest.approx(0.1)


def test_analyse_names_the_phase_and_the_joint_and_reads_the_supply():
    names = list(CB.NAME_TO_ID)
    n, nsub = 200, 10
    tau = np.zeros((n * nsub, len(names)))
    k = names.index("L_shoulder")
    tau[100 * nsub:150 * nsub, k] = 2.0                     # ticks 100-149
    tau[20 * nsub, k] = 2.5                                 # one early substep: in peak_sub only
    labels = ["roll"] * 90 + ["press"] * 110
    w0 = np.full(len(names), 4.0)
    volts = np.full(n * nsub, 11.1)
    volts[100 * nsub:130 * nsub] = 9.8                      # 30 ticks at the guard's line
    out = GC.analyse(names, tau, np.zeros_like(tau), w0, volts, 0.02, labels, nsub, supply=(11.1, 0.5))
    idle = CB.SM.I_IDLE * len(names)
    assert out["motor"]["peak"] == pytest.approx(idle + 2.0 / CB.SM.KT)
    assert out["motor"]["peak_sub"] == pytest.approx(
        min(idle + 2.5 / CB.SM.KT, idle - CB.SM.I_IDLE + CB.SM.I_STALL_12V * 11.1 / 12))
    for m in out.values():
        assert m["label"] == m["label_w1s"] == "press"
        assert max(m["joints"], key=m["joints"].get) == "L_shoulder"
        assert m["servo"][1] == "L_shoulder"
    assert out["bridge"]["vmin"] == pytest.approx(9.8)
    assert out["bridge"]["guard"] == pytest.approx(0.6)
    assert out["motor"]["vmin"] == pytest.approx(11.1 - 0.5 * out["motor"]["peak"])


def test_cells():
    assert GC.cell_terms("C") == ({}, None)
    terms, chain = GC.cell_terms("D@0.11/12.6")
    assert terms == dict(GC.BODY_D, supply_sag_ohm=[0.11, 0.11], supply_voltage=12.6) and chain is None
    assert "supply_voltage" not in GC.BODY_D                # the constant is not written to
    assert GC.cell_terms("D_meas")[1] == "measured"


def test_labels_follow_the_reference_from_its_phase():
    import eval_precision as ep
    npz = "getup_ref_v6ar_fwdk_supine.npz"
    lab = [str(x) for x in np.load(os.path.join(SIM, npz))["label"]]
    t0 = ep.ref_prone_phase(npz)
    got = GC.tick_labels(npz, t0, 3100, 0.02)
    assert got[0] == lab[int(round(t0 / 0.02))] and got[-1] == "stand" and "press" in got


def test_recording_does_not_change_the_rollout():
    import eval_precision as ep
    import robot_plant
    kw = robot_plant.robot_env_kwargs()
    held = {k: v for k, v in kw["held_joints"].items() if robot_plant._role(k) not in ("shoulder", "elbow")}
    cfg = dict(kw, held_joints=held, rise_ref_npz="getup_ref_v6ar_fwdk_prone.npz", rise_ref_residual=0.15,
               w_rise_ref=8.0, rise_ref_hold=True, precision=True, action_map="full")
    name = "recover_prone_fwd"
    env = ep.make_env(cfg, 1.0, True, kw["xml_path"], extra=ep.ENV_EXTRA[name])
    act = np.zeros(env.action_space.shape[0], np.float32)

    def roll():
        r = ep.run_one(env, lambda obs: act, ep._registry()[name][1], seed=7, record=False,
                       N=float(env._nominal_h), mass=float(env.model.body_mass.sum()))
        return r["heights"], np.array(env.data.qpos)
    h0, q0 = roll()
    with GC.Recorder(env) as rec:
        h1, q1 = roll()
    assert h0 == h1 and np.array_equal(q0, q1)
    assert len(rec.tau) >= len(h1) * env.n_substeps
    assert np.array_equal(rec.tau[-1], env._servo_tau)
    import mujoco
    assert mujoco.mj_step is rec._step                      # put back
