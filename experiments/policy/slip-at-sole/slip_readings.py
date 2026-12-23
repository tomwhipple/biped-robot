#!/usr/bin/env python3
"""The slip penalty per step under both readings, on stored walking policies (#434; CPU only).

    slip_readings.py [--plant D|C] [--runs-dir DIR] RUN [RUN ...]

The referee's env (domain randomised), 6 commands x 4 seeds x 6 s, the first second left out. Charge = the run's
w_feet_slip x speed of each foot in contact, per control step, by where the gait clock has that foot: stance half or
swing half (a foot still down in its swing half drags or lands early). "centre" is the sole's centre point, the
reading of the scorecard's foot_slip. Plant D = the run's own; C = roll play + inset sole, as the night planner's.
Record: docs/design-v6/2026-12-23-slip-at-sole.md
"""
import argparse
import json
import os
import sys

import numpy as np

ROOT = os.path.abspath(os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "..", ".."))
sys.path[:0] = [ROOT, os.path.join(ROOT, "sim"), os.path.join(ROOT, "sim", "mjx")]
os.environ.setdefault("JAX_PLATFORMS", "cpu")

import eval_precision as E  # noqa: E402
import paths  # noqa: E402
import walker_env as W  # noqa: E402

CMDS = {"stand": (0, 0, 0), "fwd 0.06": (0.06, 0, 0), "fwd 0.12": (0.12, 0, 0), "fwd 0.24": (0.24, 0, 0),
        "side 0.1": (0, 0.1, 0), "turn 0.5": (0, 0, 0.5)}
PLANT_C = dict(footoff_sag=None, sole_in_mm="L=8,R=-12",
               roll_play_deg=W.parse_roll_play_deg("L_hip=4:10,R_hip=6:10,L_ankle=2:3,R_ankle=0:2"))


def centre_speed(env):
    d, out = env.data, []
    for bid, g in zip(env._foot_bids, env._sole_gids):
        p = d.geom_xpos[g] - d.geom_xmat[g].reshape(3, 3)[:, 2] * env.model.geom_size[g][2]
        v = d.cvel[bid]
        out.append(np.linalg.norm((v[3:] + np.cross(v[:3], p - d.subtree_com[1]))[:2]))
    return np.array(out)


def measure(run_dir, plant, seeds=4, secs=6.0, skip=1.0):
    with open(os.path.join(run_dir, "config.json")) as f:
        cfg = json.load(f)
    env = E.make_env(cfg, secs + 2, False, paths.resolve_plant(cfg["xml_path"]), extra=PLANT_C if plant == "C" else None)
    act = E.load_policy(run_dir, env.observation_space.shape[0], env.action_space.shape[0])
    rows, falls = {}, 0
    for name, c in CMDS.items():
        acc = []                                     # per step: contact (2), swing half (2), 3 readings (2 each)
        for seed in range(seeds):
            drv = E.Driver(env, act, seed, False)
            for t in range(int(secs / env.control_dt)):
                _, term = drv.step((*c, 1.0, 0.0, 0.0, 0.0))
                if t * env.control_dt >= skip:
                    s = np.sin(env._gait_phase) if any(c) else 0.0
                    com = np.linalg.norm(env.data.cvel[list(env._foot_bids), 3:5], axis=1)
                    acc.append([env._foot_contacts(), (s > 0, s < 0), com, env._sole_slip(), centre_speed(env)])
                if term:
                    falls += 1
                    break
        rows[name] = np.array(acc, float)
    rows["moving"] = np.concatenate([rows[k] for k in CMDS if k != "stand"])
    return float(cfg["w_feet_slip"]), rows, falls


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--plant", choices=["D", "C"], default="D")
    ap.add_argument("--runs-dir", default=os.path.join(ROOT, "sim", "runs"))
    ap.add_argument("runs", nargs="+")
    a = ap.parse_args()
    for run in a.runs:
        w, rows, falls = measure(os.path.join(a.runs_dir, run), a.plant)
        print(f"\n{run}, plant {a.plant}, w {w}, falls {falls}\n\n"
              "| command | at the CoM (stance + swing half) | at the sole (stance + swing half) | sole centre | "
              "swing half in contact |\n|---|---|---|---|---|")
        for name, r in rows.items():
            con, sw = r[:, 0], r[:, 1]

            def ch(k, half=1.0):
                return w * np.sum(con * half * r[:, k]) / len(r)
            down = np.sum(con * sw) / max(np.sum(sw), 1)
            print(f"| {name} | {ch(2):.4f} ({ch(2, 1 - sw):.4f} + {ch(2, sw):.4f}) | "
                  f"{ch(3):.4f} ({ch(3, 1 - sw):.4f} + {ch(3, sw):.4f}) | {ch(4):.4f} | {down:.2f} |")


if __name__ == "__main__":
    main()
