"""#137 / #417 Falls on the open floor (docs/design-v6/2027-01-01-open-floor-falls.md): many referee cells, one line
per episode, on the seeds the cards use (100 i + 7). Each episode is sim/walk_v9_onset.py's. CPU only.

A CELL is RUN[@REF][+KEY=VAL...]:
  RUN        r19_labc_s1_s128r24d1 (the robot_v9_walk_ is put in front); zero = the zero action on R7's config
  @REF       another walking controller than the run's own: a7, a3, v10r
  +xml=NAME  another plant (build/v6/sim/NAME)
  +scale=S   the policy's correction times S;  +scen=line_1m  another scenario than push_gauntlet
  +vx=V      walk at V instead of the card's 0.4 m/s (the whole card, so not with line_1m)
  +seenvx=V  the card's command for the controller, but V in the policy's observation while it is above V
  +noise=S:K gaussian noise of S on the policy's action, stream K
  +set:K=V   one draw changed after the reset (walk_v9_onset / walk_v9_yaw707 --set), e.g. +set:rock=0 +set:zero=0;
             several joints: +set:zero_j=hip_roll.and.ankle_roll;  +set:push=0.000001: no shoves
  +k:K=V     one constant of the controller changed;  +chain=off  the referee without the measured servo chain

usage (worktree root; CUDA_VISIBLE_DEVICES= JAX_PLATFORMS=cpu OMP_NUM_THREADS=1):
  .venv/bin/python sim/walk_v9_openfloor.py run OUT.jsonl CELL [CELL ...] [--i0 0 --n 128] [--seeds 7,107] [--workers 6]
                                            [--npz DIR]
  .venv/bin/python sim/walk_v9_openfloor.py table OUT.jsonl [...]      falls per cell, which seeds, when, which way
"""
import argparse
import json
import math
import os
import sys

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(ROOT, "sim"))
REFS = {"a3": "analytic3", "a7": "analytic7", "v10r": "walk_ref_v6ar_v10r.npz"}
ZERO_CFG = "robot_v9_walk_r7_labc_s128r24d1"      # whose config the zero action runs on


def parse(cell):
    head, *opts = cell.split("+")
    run, _, ref = head.partition("@")
    kw = dict(scen="push_gauntlet", ref=REFS.get(ref, ref) or None, sets=[], kset=[])
    if run == "zero":
        kw.update(run=ZERO_CFG, zero=True)
    else:
        kw.update(run="robot_v9_walk_" + run)
    for o in opts:
        k, _, v = o.partition("=")
        if k.startswith("set:"):
            kw["sets"].append(f"{k[4:]}={v.replace('.and.', '+')}")
        elif k.startswith("k:"):
            kw["kset"].append(f"{k[2:]}={v}")
        elif k == "scale":
            kw["scale"] = float(v)
        elif k == "vx":
            kw["cmdover"] = dict(vx=float(v), t1=99.0)
        elif k == "seenvx":
            kw["seen_vx"] = float(v)
        elif k == "noise":
            a, _, n = v.partition(":")
            kw.update(anoise=float(a), nseed=int(n or 0))
        elif k in ("xml", "scen", "chain"):
            kw[k] = v
        else:
            raise SystemExit(f"{cell}: {o}?")
    return kw


def rock_of(draw):
    """the draw's per-leg calibration tilt (deg), half the left / right difference (walk_v9_onset --set rock=)"""
    z = draw["zero_deg"]
    t = [-(z[f"{s}_ankle"] - z[f"{s}_knee"] + z[f"{s}_hip_pitch"]) for s in "LR"]
    return 0.5 * (t[0] - t[1])


def work(job):
    import walk_v9_onset as O
    cell, seeds, npz = job
    kw = parse(cell)
    rows = []
    for s in seeds:
        out = os.path.join(npz, f"{cell.replace('/', '_')}__{s}.npz") if npz else None
        r = O.episode(seed=s, tag=f"{cell}|{s}", out=out, **kw)
        r["rock"] = rock_of(r["draw"])
        rows.append(dict(r, cell=cell))
    O._CACHE.clear()
    return rows


def cmd_run(a):
    import multiprocessing as mp
    import walk_v9_onset as O
    seeds = [int(x) for x in a.seeds.split(",")] if a.seeds else [100 * i + 7 for i in range(a.i0, a.i0 + a.n)]
    done = set()
    if os.path.exists(a.out):
        done = {json.loads(x)["tag"] for x in open(a.out)}
    jobs = [(c, [s for s in seeds if f"{c}|{s}" not in done], a.npz and os.path.abspath(a.npz)) for c in a.cells]
    jobs = [j for j in jobs if j[1]]
    with mp.get_context("spawn").Pool(a.workers, initializer=O._init_worker) as pool, open(a.out, "a") as f:
        for rows in pool.imap_unordered(work, jobs):
            for r in rows:
                f.write(json.dumps(r, default=float) + "\n")
            f.flush()
            print(f"{rows[0]['cell']:48s} {sum(r['fell'] for r in rows):3d} of {len(rows)}", flush=True)


def wilson(k, n, z=1.96):
    p, d = k / n, 1 + z * z / n
    c, h = p + z * z / (2 * n), z * math.sqrt(p * (1 - p) / n + z * z / (4 * n * n))
    return (c - h) / d, (c + h) / d


def cmd_table(a):
    cells = {}
    for p in a.out:
        for x in open(p):
            r = json.loads(x)
            cells.setdefault(r["cell"], {})[r["seed"]] = r
    for c, d in cells.items():
        f = sorted((r for r in d.values() if r["fell"]), key=lambda r: r["seed"])
        lo, hi = wilson(len(f), len(d))
        print(f"{c:44s} {len(f):3d}/{len(d)} ({100 * lo:.1f}-{100 * hi:.1f} %)  "
              + "  ".join(f"{r['seed']}:{r['t_end']:.1f}{r['fall_dir'][0]}({r['rock']:+.1f})" for r in f))


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    sp = p.add_subparsers(dest="cmd", required=True)
    r = sp.add_parser("run")
    r.add_argument("out")
    r.add_argument("cells", nargs="+")
    r.add_argument("--i0", type=int, default=0)
    r.add_argument("--n", type=int, default=128)
    r.add_argument("--seeds")
    r.add_argument("--workers", type=int, default=6)
    r.add_argument("--npz", help="directory for a per-tick npz of every episode")
    t = sp.add_parser("table")
    t.add_argument("out", nargs="+")
    a = p.parse_args()
    {"run": cmd_run, "table": cmd_table}[a.cmd](a)


if __name__ == "__main__":
    main()
