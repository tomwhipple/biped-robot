"""#417 tables for the walk-onset fall (section 23) from sim/walk_v9_onset.py batch output (JSON lines).

usage (worktree root):
  .venv/bin/python sim/walk_v9_onset_report.py cf OUT.jsonl            seed-707 counterfactuals: falls of n per arm
  .venv/bin/python sim/walk_v9_onset_report.py sample OUT.jsonl [...]  per subject x scenario x chain: falls, onset
                                                                       falls (< 5 s, no contact), back / fwd
  .venv/bin/python sim/walk_v9_onset_report.py draws OUT.jsonl SUBJ SCEN SEED   one seed's draw against the sample's
"""
import collections
import json
import sys

import numpy as np


def load(paths):
    rows = []
    for p in paths:
        for line in open(p):
            try:
                r = json.loads(line)
            except json.JSONDecodeError:
                continue
            if "error" in r:
                print("ERROR", r.get("tag"), r["error"], file=sys.stderr)
                continue
            rows.append(r)
    return rows


def cf(rows):
    g = collections.OrderedDict()
    for r in rows:
        who, scen, seed, ch, arm, ns = r["tag"].split("|")
        g.setdefault(arm, {}).setdefault(who, []).append(r)
    subs = sorted({r["tag"].split("|")[0] for r in rows}, key=lambda s: ("z" not in s, s))
    print("| arm | " + " | ".join(f"{s} falls (t)" for s in subs) + " |")
    print("|---|" + "---|" * len(subs))
    for arm, d in g.items():
        cells = []
        for s in subs:
            rs = d.get(s, [])
            if not rs:
                cells.append("–")
                continue
            f = [x for x in rs if x["fell"]]
            ts = " ".join(f"{x['t_end']:.1f}{'b' if x.get('fall_dir') == 'back' else 'f' if x.get('fall_dir') == 'fwd' else 's'}"
                          for x in sorted(f, key=lambda x: x["nseed"]))
            cells.append(f"{len(f)}/{len(rs)}" + (f" ({ts})" if f else ""))
        print(f"| {arm} | " + " | ".join(cells) + " |")


def sample(rows):
    g = collections.OrderedDict()
    for r in rows:
        who, scen, seed, ch, k = r["tag"].split("|")
        g.setdefault((who, scen, ch, k), []).append(r)
    print("| subject | scenario | chain | k | n | falls | onset falls (< 5 s, no contact) | back / fwd / side (onset) | "
          "onset seeds | other falls < 5 s |")
    print("|---|---|---|---|---|---|---|---|---|---|")
    for (who, scen, ch, k), rs in g.items():
        f = [x for x in rs if x["fell"]]
        on = [x for x in f if x.get("onset_fall")]
        dirs = collections.Counter(x.get("fall_dir") for x in on)
        early = [x for x in f if x["t_end"] < 5.0 and not x.get("onset_fall")]
        print(f"| {who} | {scen} | {ch} | {k or '-'} | {len(rs)} | {len(f)} | {len(on)} | "
              f"{dirs.get('back', 0)} / {dirs.get('fwd', 0)} / {dirs.get('side', 0)} | "
              f"{' '.join(str(x['seed']) for x in sorted(on, key=lambda x: x['seed']))} | "
              f"{' '.join(str(x['seed']) for x in sorted(early, key=lambda x: x['seed']))} |")


def _flat(d):
    out = {}
    for k in ("torso_kg", "com_dx_mm", "com_dy_mm", "com_dz_mm", "kp", "kd_f", "stall_f", "noload_f", "imu_pitch_deg",
              "imu_roll_deg", "gait_hz", "floor_mu"):
        out[k] = d[k]
    for k, v in d["zero_deg"].items():
        out["zero " + k] = v
    for i, v in enumerate(d.get("footoff_sag_deg") or []):
        out[f"sag {'LR'[i]}"] = v
    for i, v in enumerate(d.get("gyro_bias_dps") or []):
        out[f"gyro bias {'xyz'[i]}"] = v
    return out


def draws(rows, who, scen, seed):
    rs = [r for r in rows if r["tag"].startswith(f"{who}|{scen}|") and r.get("draw")]
    one = [r for r in rs if r["seed"] == seed]
    if not one:
        raise SystemExit("seed not in the sample")
    X = [_flat(r["draw"]) for r in rs]
    me = _flat(one[0]["draw"])
    cmds = np.array([r["cmd0"] for r in rs if r.get("cmd0")])
    print(f"{len(rs)} draws of {scen} (subject {who})")
    print("| quantity | seed value | sample mean ± sd | percentile |")
    print("|---|---|---|---|")
    for k in me:
        v = np.array([x[k] for x in X])
        pct = 100.0 * float(np.mean(v < me[k]))
        flag = " **" if pct <= 5 or pct >= 95 else ""
        print(f"| {k} | {me[k]:+.3f}{flag} | {v.mean():+.3f} ± {v.std():.3f} | {pct:.0f} |")
    c0 = one[0].get("cmd0")
    if c0 is not None and len(cmds):
        for i, n in enumerate(("cmd vx", "cmd vy", "cmd wz")):
            pct = 100.0 * float(np.mean(cmds[:, i] < c0[i]))
            print(f"| first {n} | {c0[i]:+.3f} | {cmds[:, i].mean():+.3f} ± {cmds[:, i].std():.3f} | {pct:.0f} |")


def sag_tilt(zd):
    """the torso's forward tilt (deg) each leg's pitch-chain zero offsets give while it stands alone with its
    sole flat: the physical sole pitch relative to the pelvis gains off_ankle - off_knee + off_hip_pitch
    (walk_ref_analytic.leg_ik: q_ankle = sole_pitch + q_knee - q_hip), which tips the pelvis back by as much.
    Returns (L, R, mean = the lean, half difference = the per-step rocking)"""
    t = [-(zd[f"{s}_ankle"] - zd[f"{s}_knee"] + zd[f"{s}_hip_pitch"]) for s in "LR"]
    return t[0], t[1], 0.5 * (t[0] + t[1]), 0.5 * (t[0] - t[1])


def sag(rows):
    """per subject x scenario x chain: the onset fallers' pitch-chain tilts against the sample's"""
    g = collections.OrderedDict()
    for r in rows:
        who, scen, seed, ch, k = r["tag"].split("|")
        if r.get("draw"):
            g.setdefault((who, scen, ch, k), []).append(r)
    for (who, scen, ch, k), rs in g.items():
        T = np.array([sag_tilt(r["draw"]["zero_deg"]) for r in rs])
        on = [i for i, r in enumerate(rs) if r.get("onset_fall")]
        fl = [i for i, r in enumerate(rs) if r["fell"] and not r.get("onset_fall")]
        sd_m, sd_d = T[:, 2].std(), T[:, 3].std()
        desc = "; ".join(f"{rs[i]['seed']}: L {T[i, 0]:+.1f} R {T[i, 1]:+.1f} lean {T[i, 2]:+.1f} rock {T[i, 3]:+.1f} "
                         f"(|rock| rank {int(np.sum(np.abs(T[:, 3]) >= abs(T[i, 3])))} of {len(rs)}) "
                         f"{rs[i].get('fall_dir')} {rs[i]['t_end']:.1f}s" for i in on)
        print(f"{who} {scen} {ch} {k or '-'}: lean sd {sd_m:.2f}, rock sd {sd_d:.2f}; |rock| > 3: "
              f"{int(np.sum(np.abs(T[:, 3]) > 3))}; onset fallers: {desc or 'none'}; other fallers' |rock| median "
              f"{np.median(np.abs(T[fl, 3])) if fl else float('nan'):.1f} (all {np.median(np.abs(T[:, 3])):.1f})")


def main():
    k = sys.argv[1]
    if k == "cf":
        cf(load(sys.argv[2:]))
    elif k == "sample":
        sample(load(sys.argv[2:]))
    elif k == "sag":
        sag(load(sys.argv[2:]))
    elif k == "draws":
        draws(load([sys.argv[2]]), sys.argv[3], sys.argv[4], int(sys.argv[5]))


if __name__ == "__main__":
    main()
