"""The in-range straight-walk probe of the walk-v9 record (docs/design-v6/2026-12-18-walk-v9.md 5.4, then
/tmp/walkv9_scripts/speed_probe.py, not in git): a straight walk at a fixed vx for 10 s after a 1 s stand on
the referee's hardware-claim env (eval_precision.make_env from the run's config.json), 8 seeds (100 i + 7, as
the referee). Prints falls of 8 and the mean forward travel per speed.

--walk-ref-replay [REF] grades the analytic walking reference at a zero action instead of the run's policy
(eval_precision.apply_walk_ref_replay; #417), --walk-ref-feedback with its IMU feedback. --servo-chain NAME
adds the servo response the default referee leaves out (eval_precision.SERVO_CHAINS; default off).

usage (worktree root): .venv/bin/python sim/walk_speed_probe.py RUN[,RUN...] [--speeds 0.12,0.18,0.24]
       [--walk-ref-replay [REF]] [--walk-ref-feedback] [--servo-chain off|measured|factory|train-fast|...]
"""
import argparse
import json
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, "mjx"))
sys.path.insert(0, HERE)
sys.path.insert(0, os.path.dirname(HERE))
import numpy as np  # noqa: E402

SECS = 11.0


def factory(v):
    def build():
        ev = {}

        def ctrl(t, gt, ev):
            if "x0" not in ev:
                ev.update(x0=gt["x"], y0=gt["y"], yaw0=gt["yaw"])
            ev["dx"] = gt["x"] - ev["x0"]
            return (0, 0, 0, 1, 0) if t < 1.0 else (v, 0, 0, 1, 0)
        return ctrl, ev

    def evaluate(rows, ev, fell, N, shared):
        return dict(success=not fell, metrics=dict(dx=float(ev.get("dx", 0.0))), headline="")
    return build, evaluate


def probe(run, speeds, walk_ref=None, feedback=False, seeds=8, servo_chain=None):
    """{v: (falls, mean dx)} for the run (or its config with the walking reference replayed)"""
    import eval_precision as EP
    import paths
    rd = os.path.join(HERE, "runs", run)
    cfg = json.load(open(os.path.join(rd, "config.json")))
    if walk_ref:
        EP.apply_walk_ref_replay(cfg, walk_ref, feedback)
    xml = paths.resolve_plant(cfg["xml_path"])
    out = {}
    for v in speeds:
        env = EP.make_env(cfg, SECS, False, xml, servo_chain=servo_chain)
        na = env.action_space.shape[0]
        if walk_ref:
            def act(obs):
                return np.zeros(na, dtype=np.float32)
        else:
            act = EP.load_policy(rd, env.observation_space.shape[0], na)
        mass = float(env.model.body_mass.sum())
        N = float(env._nominal_h)
        falls, dx = 0, []
        for i in range(seeds):
            r = EP.run_one(env, act, factory(v), 100 * i + 7, False, N, mass)
            falls += bool(r["fell"])
            dx.append(r["metrics"]["dx"])
        out[v] = (falls, float(np.mean(dx)))
    return out


def main():
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("runs")
    ap.add_argument("--speeds", default="0.12,0.18,0.24")
    ap.add_argument("--walk-ref-replay", nargs="?", const="analytic", default=None)
    ap.add_argument("--walk-ref-feedback", action="store_true")
    ap.add_argument("--servo-chain", default="off")
    a = ap.parse_args()
    os.chdir(os.path.join(HERE, "mjx"))
    speeds = [float(x) for x in a.speeds.split(",")]
    for run in a.runs.split(","):
        res = probe(run, speeds, a.walk_ref_replay, a.walk_ref_feedback, servo_chain=a.servo_chain)
        tag = (f" [walk ref {a.walk_ref_replay}{' + feedback' if a.walk_ref_feedback else ''}, zero action]"
               if a.walk_ref_replay else "")
        if a.servo_chain != "off":
            tag += f" [servo chain {a.servo_chain}]"
        print(f"{run}{tag}: " + " | ".join(f"v {v:.2f}: falls {f}/8 dx {d:.2f} m" for v, (f, d) in res.items()),
              flush=True)


if __name__ == "__main__":
    main()
