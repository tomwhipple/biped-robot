"""The servo bus current of a get-up, as the referee grades it (#417, #371; 2026-12-31).

sim/current_budget.py --trace refs prices the get-up REFERENCES, replayed open loop on one body.
This prices what the get-up cards grade: a trained student (or its reference with no policy) through
sim/mjx/eval_precision.py's own env, start states, seeds and pass rule (run_one), with the same two
current models (current_budget.servo_amps: "motor" upper, "bridge" lower) summed over the four
power-lite branches (current_budget.branch_amps). The rollout is only read, never changed.

Bodies (--cells; each is the run's own config plus the terms below, so two runs compare):

  C       the nominal body of the get-up cards: the run's config, the referee's servo and friction DR
  D       the uncertain body of the get-up cards (robot_getup_x6k_dr's terms, BODY_D)
  C_sag   C on a supply of 0.23 ohm, the high estimate of the power-lite path (the cards' servo cell)
  D_meas  D with the referee's measured servo chain (dead time, lag, goal speed)
  C@0.11/12.6 (or D@...)   the body on a supply of 0.11 ohm and 12.6 V open circuit

Figures, over the whole episode (the get-up and the stand after it), per model:

  peak      the worst 20 ms tick (the torque and speed of its last 2 ms substep, as current_budget)
  peak_sub  the worst 2 ms substep
  w100ms, w1s, w2s   the largest mean over 0.1, 1 and 2 s
  held500ms the highest level held without a break for 0.5 s (the pack guard's confirm time)
  over<A>   seconds above A amps; run<A> the longest unbroken time above A
  a branch's peak and w2s; the keyframe and the joints of the peak tick and of the worst 1 s
  with a supply resistance: vmin, the lowest servo voltage, and guard, the longest unbroken time it
            is at the pack guard's landing line (battguard kLand3S, 9.9 V; it lands the robot after
            0.5 s). Lower: the voltage the servos ran on (supply_sag prices it with the bridge
            model). Upper: V0 - R x the upper current, after the fact (the servos did not run on it)

Run:
  SIM_WORKERS=6 .venv/bin/python sim/getup_current.py \
      --case kneel=robot_getup_x10k_kneel_z_s1_s128r24an3 \
      --case kneel_ref=robot_getup_x10k_kneel_z_s1_s128r24an3@getup_ref_v6ar_fwdk \
      --episodes 32 --out /tmp/getup_current.json

A case is LABEL=RUN (the student) or LABEL=RUN@STEM (no policy: zero action on STEM_prone.npz from
the front and STEM_supine.npz from the back, as eval_precision --ref-replay). --runs: where the
runs are (default sim/runs).
"""
from __future__ import annotations

import argparse
import json
import os
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, ".."))
sys.path.insert(0, HERE)
sys.path.insert(0, os.path.join(HERE, "mjx"))
os.environ.setdefault("MUJOCO_GL", "disabled")

import current_budget as CB  # noqa: E402

# the uncertain body the get-up cards call D: robot_getup_x6k_dr's training terms
BODY_D = dict(imu_mount_deg=3.0, joint_frictionloss_range=[0.1, 0.4], torso_com_x=0.01, torso_com_y=0.015,
              torso_com_z=0.015, torso_mass_range=0.25, zero_offset_deg=2.0)
# name -> (config terms, the referee's --servo-chain)
CELLS = {"C": ({}, None),
         "D": (BODY_D, None),
         "C_sag": (dict(supply_sag_ohm=[0.23, 0.23]), None),
         "D_meas": (BODY_D, "measured")}
LAND_V = 9.95       # below this a servo's voltage register (0.1 V steps) reads 9.9 V: battguard kLand3S
STARTS = {"back": "supine", "front": "prone"}
LEVELS_A = (5.0, 10.0, 12.0, 15.0)      # the General Driver; the protection board's continuous rating;
#                                         #371's check; F1 and the protection board's lowest trip


def cell_terms(cell):
    """a --cells name -> (config terms, the referee's --servo-chain); NAME@OHM/VOLTS adds a supply"""
    name, _, supply = cell.partition("@")
    terms, chain = CELLS[name]
    if supply:
        ohm, volts = (float(x) for x in supply.split("/"))
        terms = dict(terms, supply_sag_ohm=[ohm, ohm], supply_voltage=volts)
    return terms, chain


def longest_run(mask):
    """the longest unbroken run of True, in samples"""
    best = run = 0
    for m in np.asarray(mask, dtype=bool):
        run = run + 1 if m else 0
        best = max(best, run)
    return best


def held_level(a, n):
    """the highest level `a` stays at or above for n samples in a row (the largest moving minimum)"""
    a = np.asarray(a, dtype=float)
    if len(a) < n:
        return float(a.min())
    return float(np.lib.stride_tricks.sliding_window_view(a, n).min(axis=1).max())


def worst_at(a, n):
    """the first sample of the n-sample window with the largest mean"""
    a = np.asarray(a, dtype=float)
    if len(a) <= n:
        return 0
    c = np.concatenate([[0.0], np.cumsum(a)])
    return int(np.argmax(c[n:] - c[:-n]))


def bus_figures(bus, dt, bus_sub=None):
    """the figures of one bus-current trace (one sample per control tick, dt s apart)"""
    bus = np.asarray(bus, dtype=float)
    def n(s):
        return int(round(s / dt))
    out = dict(peak=float(bus.max()), w100ms=CB.worst_window(bus, n(0.1)), w1s=CB.worst_window(bus, n(1.0)),
               w2s=CB.worst_window(bus, n(2.0)), held500ms=held_level(bus, n(0.5)),
               rms=float(np.sqrt(np.mean(bus ** 2))), mean=float(bus.mean()))
    for lim in LEVELS_A:
        out[f"over{lim:g}"] = float((bus > lim).sum() * dt)
        out[f"run{lim:g}"] = longest_run(bus > lim) * dt
    if bus_sub is not None:
        out["peak_sub"] = float(np.max(bus_sub))
    return out


def analyse(names, tau, qd, w0, volts, dt, labels, nsub, supply=None):
    """{model: figures} of one episode. tau, qd: (substeps, servos); volts a number or (substeps,);
    labels: the reference keyframe of each control tick; nsub substeps a tick; supply: (V0, ohm)."""
    last = slice(nsub - 1, None, nsub)
    volts = np.broadcast_to(np.asarray(volts, dtype=float), (len(tau),))[:, None]
    out = {}
    for model in CB.CURRENT_MODELS:
        i_sub = CB.servo_amps(names, tau, qd, w0, volts, model)
        i_j = i_sub[last]
        br = CB.branch_amps(names, i_j)
        bus = br["bus"]
        r = bus_figures(bus, dt, CB.branch_amps(names, i_sub)["bus"])
        k, k1, n1 = int(np.argmax(bus)), worst_at(bus, int(round(1.0 / dt))), int(round(1.0 / dt))
        w1 = i_j[k1:k1 + n1].mean(axis=0)
        r.update(t_peak=k * dt, label=labels[k], joints=dict(zip(names, i_j[k].tolist())),
                 t_w1s=k1 * dt, label_w1s=labels[min(k1 + n1 // 2, len(labels) - 1)],
                 joints_w1s=dict(zip(names, w1.tolist())),
                 branches={b: dict(peak=float(a.max()), w2s=CB.worst_window(a, int(round(2.0 / dt))))
                           for b, a in br.items() if b.startswith("J")},
                 servo=max(zip(i_j.max(axis=0).tolist(), names)))
        if supply is not None:
            v = volts[last, 0] if model == "bridge" else supply[0] - supply[1] * bus
            r.update(vmin=float(v.min()), guard=longest_run(v < LAND_V) * dt)
        over = bus > 5.0
        r["over5_by_label"] = {lb: float(sum(o and x == lb for o, x in zip(over, labels)) * dt)
                               for lb in dict.fromkeys(labels)}
        r["peak_by_label"] = {lb: float(max(b for b, x in zip(bus, labels) if x == lb))
                              for lb in dict.fromkeys(labels)}
        out[model] = r
    return out


class Recorder:
    """every servo's torque and joint speed at every physics substep of one env (read only)"""

    def __init__(self, env):
        import mujoco
        self.env, self._mj, self._step = env, mujoco, mujoco.mj_step
        self.tau, self.qd, self.s, self.ticks = [], [], [], 0

    def __enter__(self):
        env = self.env

        def mj_step(model, data, *a):
            if data is env.data:
                self.tau.append(np.array(env._servo_tau, dtype=float))
                self.qd.append(np.array(data.qvel[env._sqvel], dtype=float))
                self.s.append(float(env._sag_s_run) if env._sag_r is not None else 1.0)
            return self._step(model, data, *a)
        self._mj.mj_step = mj_step
        return self

    def __exit__(self, *exc):
        self._mj.mj_step = self._step


def tick_labels(npz, t0, n, dt):
    """the reference's keyframe at each of n control ticks from phase t0; "stand" after its end"""
    import eval_precision as ep
    z = np.load(ep._rise_ref_path(npz))
    lab, rdt = [str(x) for x in z["label"]], float(z["control_dt"])
    k = np.round((t0 + np.arange(n) * dt) / rdt).astype(int)
    return [lab[i] if i < len(lab) else "stand" for i in k]


def job(a):
    """a block of episodes of one (case, cell, start)"""
    import eval_precision as ep
    import paths
    import sts_servo_model as SM
    label, run, stem, cell, start, seeds, runs_dir = a
    run_dir = os.path.join(runs_dir, run)
    with open(os.path.join(run_dir, "config.json")) as f:
        cfg = json.load(f)
    terms, chain = cell_terms(cell)
    cfg.update(terms)
    if stem:
        cfg.update(rise_ref_npz=f"{stem}_{STARTS[start]}.npz", rise_ref_hold=True)
    name = f"recover_{STARTS[start]}_fwd"
    secs, factory, _ = ep._registry()[name]
    env = ep.make_env(cfg, secs, False, paths.resolve_plant(cfg["xml_path"]), extra=ep.ENV_EXTRA[name],
                      servo_chain=chain)
    n_act = env.action_space.shape[0]
    act = ((lambda obs: np.zeros(n_act, dtype=np.float32)) if stem
           else ep.load_policy(run_dir, env.observation_space.shape[0], n_act))
    names, out = list(env._servo_names), []
    for seed in seeds:
        with Recorder(env) as rec:
            r = ep.run_one(env, act, factory, seed=seed, record=False, N=float(env._nominal_h),
                           mass=float(env.model.body_mass.sum()))
        n = len(r["heights"])
        nsub = env.n_substeps
        tau, qd, s = (np.array(x[-n * nsub:]) for x in (rec.tau, rec.qd, rec.s))
        w0 = SM._per_joint(env._servo[3], len(names)) * SM._per_joint(env._w0_prof, len(names))
        labels = tick_labels(cfg["rise_ref_npz"], r["rise_t0"], n, env.control_dt)
        out.append(dict(case=label, cell=cell, start=start, seed=seed, stood=bool(r["success"]),
                        t_up=r["metrics"]["time_to_stand"], ticks=n,
                        models=analyse(names, tau, qd, w0, s * float(env.supply_voltage),
                                       float(env.control_dt), labels, nsub,
                                       None if env._sag_r is None else (float(env.supply_voltage),
                                                                        float(env._sag_r)))))
    return out


def spread(v):
    return f"{np.median(v):5.1f} ({np.min(v):.1f}-{np.max(v):.1f})"


def top_joints(eps, model, key, n=6):
    """the joints' mean share of the current at the peak (or over the worst 1 s), largest first"""
    names = list(eps[0]["models"][model][key])
    m = {j: float(np.mean([e["models"][model][key][j] for e in eps])) for j in names}
    return ", ".join(f"{j} {v:.1f}" for j, v in sorted(m.items(), key=lambda x: -x[1])[:n])


def summarise(rows):
    """print median (min-max) over the episodes that stood, per case, cell and start"""
    groups = {}
    for e in rows:
        groups.setdefault((e["cell"], e["start"], e["case"]), []).append(e)
    for (cell, start, case), eps in groups.items():
        good = [e for e in eps if e["stood"]]
        print(f"\n{cell}  {start}  {case}: stood {len(good)}/{len(eps)}" + ("" if good else "  (no figures)"))
        for model in CB.CURRENT_MODELS if good else ():
            M = [e["models"][model] for e in good]
            def col(k):
                return [m[k] for m in M]
            print(f"  {'upper' if model == 'motor' else 'lower'}: peak {spread(col('peak'))} A (2 ms "
                  f"{spread(col('peak_sub'))}), 100 ms {spread(col('w100ms'))}, 1 s {spread(col('w1s'))}, "
                  f"2 s {spread(col('w2s'))}, held 0.5 s {spread(col('held500ms'))}, rms {spread(col('rms'))}")
            print("         longest above " + ", ".join(
                f"{x:g} A {spread(col(f'run{x:g}'))} s" for x in LEVELS_A)
                + f"; total above 5 A {spread(col('over5'))} s")
            if "vmin" in M[0]:
                print(f"         servo voltage: lowest {spread(col('vmin'))} V; longest at the pack guard's line "
                      f"{spread(col('guard'))} s; 0.5 s or more, so it lands the robot, in "
                      f"{sum(g >= 0.5 - 1e-9 for g in col('guard'))} of {len(M)}")
            for key, lb, what in (("joints", "label", "peak"), ("joints_w1s", "label_w1s", "worst 1 s")):
                cnt = {}
                for m in M:
                    cnt[m[lb]] = cnt.get(m[lb], 0) + 1
                print(f"         {what} in " + ", ".join(f"{k} x{v}" for k, v in sorted(
                    cnt.items(), key=lambda x: -x[1])) + f"; A: {top_joints(good, model, key)}")
            print("         branch peak / worst 2 s (max over episodes): " + ", ".join(
                f"{b} {max(m['branches'][b]['peak'] for m in M):.1f} / {max(m['branches'][b]['w2s'] for m in M):.1f}"
                for b in M[0]["branches"]) + f"; worst servo {max(m['servo'] for m in M)[1]} "
                f"{max(m['servo'] for m in M)[0]:.1f}")
        bad = [e for e in eps if not e["stood"]]
        if bad:
            print("         not stood: upper peak " + spread([e["models"]["motor"]["peak"] for e in bad])
                  + ", 2 s " + spread([e["models"]["motor"]["w2s"] for e in bad]))


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("--case", action="append", required=True, metavar="LABEL=RUN[@STEM]")
    p.add_argument("--cells", default="C,D", help=f"of {', '.join(CELLS)}, each with an optional @OHM/VOLTS")
    p.add_argument("--starts", default="back,front")
    p.add_argument("--episodes", type=int, default=16, help="seeds 100 i + 7, the cards' own")
    p.add_argument("--runs", default=os.path.join(HERE, "runs"))
    p.add_argument("--out", default=None, help="every episode's figures, JSON")
    args = p.parse_args()
    jobs = []
    for c in args.case:
        label, spec = c.split("=", 1)
        run, _, stem = spec.partition("@")
        for cell in args.cells.split(","):
            for start in args.starts.split(","):
                seeds = [100 * i + 7 for i in range(args.episodes)]
                jobs += [(label, run, stem, cell, start, seeds[k:k + 8], args.runs)
                         for k in range(0, len(seeds), 8)]
    n = min(int(os.environ.get("SIM_WORKERS", "6")), len(jobs))
    if n <= 1:
        res = [job(j) for j in jobs]
    else:
        from multiprocessing import get_context
        with get_context("spawn").Pool(n) as pool:
            res = pool.map(job, jobs, chunksize=1)
    rows = [e for r in res for e in r]
    if args.out:
        with open(args.out, "w") as f:
            json.dump(rows, f)
    print("get-up bus current (sim/getup_current.py): " + "; ".join(args.case) + f"; {args.episodes} seeds each.\n"
          "median (min-max) over the get-ups that stood; upper = motor-current model, lower = lossless bridge")
    summarise(rows)


if __name__ == "__main__":
    main()
