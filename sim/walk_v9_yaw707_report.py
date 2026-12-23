"""#417 The tables of docs/design-v6/2026-12-23-v9-seed707-yaw.md, from what sim/walk_v9_yaw707.py wrote under
build/v9_seed707_yaw/ (numbers only; no simulator runs here).

  .venv/bin/python sim/walk_v9_yaw707_report.py [draws|spin|cf|sample|drift|bench|all]
"""
import json
import math
import os
import sys
from collections import defaultdict

import numpy as np

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
B = os.path.join(ROOT, "build", "v9_seed707_yaw")
PADS = ("hl", "hr", "hil", "hir", "til", "tir", "tl", "tr")
SEEDS8 = [100 * i + 7 for i in range(8)]
SEEDS64 = [100 * i + 7 for i in range(64)]


def jl(name):
    return [json.loads(x) for x in open(os.path.join(B, name))]


def pct(vals, v):
    return 100.0 * float(np.mean(np.array(vals) < v))


def draws():
    D = json.load(open(os.path.join(B, "draws_line_64.json")))
    print("| quantity | " + " | ".join(str(s) for s in SEEDS8) + " | 64 draws: mean ± sd | 707's percentile of 64 |")
    print("|---" * 11 + "|")
    sc = [("floor_mu", "floor μ (does not reach the feet)", 2), ("pad_mu", "foot contact μ (pads)", 2),
          ("pad_torsion", "pad torsional friction, m", 3), ("torso_kg", "torso mass, kg", 3),
          ("com_dx_mm", "torso CoM dx, mm", 1), ("com_dy_mm", "torso CoM dy, mm", 1), ("com_dz_mm", "torso CoM dz, mm", 1),
          ("total_kg", "total mass, kg", 3), ("kp", "servo kp (nominal 12)", 2), ("kd_f", "servo kd ×", 3),
          ("stall_f", "stall torque ×", 3), ("noload_f", "no-load speed ×", 3), ("imu_mount_deg", "IMU mount error, deg", 2),
          ("imu_pitch_deg", "IMU mount, pitch part, deg", 2), ("gait_hz", "gait clock, Hz", 3), ("dq_win", "dq obs window", 0),
          ("init_q_rms_deg", "initial joint noise, rms deg", 2), ("lash_deg", "backlash, deg (fixed)", 2),
          ("latency_ms", "latency, ms (fixed)", 1), ("joint_frictionloss", "joint frictionloss, N m (fixed)", 2)]
    for k, lab, nd in sc:
        a = [D[str(s)][k] for s in SEEDS64]
        v = [D[str(s)][k] for s in SEEDS8]
        cells = [f"**{x:.{nd}f}**" if s == 707 else f"{x:.{nd}f}" for s, x in zip(SEEDS8, v)]
        print(f"| {lab} | " + " | ".join(cells) + f" | {np.mean(a):.{nd}f} ± {np.std(a):.{nd}f} | {pct(a, D['707'][k]):.0f} |")
    for i, lab in ((0, "foot-off sag preload L, deg"), (1, "foot-off sag preload R, deg")):
        a = [D[str(s)]["footoff_sag_deg"][i] for s in SEEDS64]
        v = [D[str(s)]["footoff_sag_deg"][i] for s in SEEDS8]
        cells = [f"**{x:.2f}**" if s == 707 else f"{x:.2f}" for s, x in zip(SEEDS8, v)]
        print(f"| {lab} | " + " | ".join(cells) + f" | {np.mean(a):.2f} ± {np.std(a):.2f} | {pct(a, D['707']['footoff_sag_deg'][i]):.0f} |")
    for j in D["707"]["zero_deg"]:
        a = [D[str(s)]["zero_deg"][j] for s in SEEDS64]
        v = [D[str(s)]["zero_deg"][j] for s in SEEDS8]
        cells = [f"**{x:+.2f}**" if s == 707 else f"{x:+.2f}" for s, x in zip(SEEDS8, v)]
        print(f"| zero offset {j}, deg | " + " | ".join(cells) + f" | {np.mean(a):+.2f} ± {np.std(a):.2f} | "
              f"{pct(a, D['707']['zero_deg'][j]):.0f} |")
    gb = [D[str(s)]["gyro_bias_dps"] for s in SEEDS8]
    print("| gyro bias x / y / z, deg/s | " + " | ".join("/".join(f"{x:+.1f}" for x in g) for g in gb) + " | | |")
    for k in ("push", "wander"):
        f = os.path.join(B, f"draws_{k}_8.json")
        if os.path.exists(f):
            P = json.load(open(f))
            same = all(json.dumps(P[s], sort_keys=True) == json.dumps(D[s], sort_keys=True) for s in P)
            print(f"\n{k}: draws identical to line_1m on all 8 seeds: {same}")
            if not same:
                print("  707 on", k, {j: P["707"]["zero_deg"][j] for j in ("L_ankle", "R_ankle", "L_hip_pitch",
                                                                          "R_hip_pitch", "R_hip_yaw")})


def spin():
    z = np.load(os.path.join(B, "ep_707_line_base.npz"))
    t = z["t"]
    yaw = np.degrees(np.unwrap(z["yaw"]))
    N, Ft, tilt, con = z["N"], z["Ft"], z["foot_tilt"], z["con"]
    print("| t, s | torso yaw | R foot: pads (N) | R pitch / roll | L foot: pads (N) | L pitch / roll | L Ft/μN | "
          "floor yaw torque about CoM, N m | lean |")
    print("|---" * 9 + "|")
    for k in range(len(t)):
        if not (2.48 <= t[k] <= 3.14) or int(round(t[k] / 0.02)) % 2:
            continue

        def pads(f):
            return " ".join(PADS[i] for i in range(8) if N[k, f, i] > 0.05) or "–"
        rl = Ft[k, 0].sum() / (0.5 * N[k, 0].sum()) if N[k, 0].sum() > 0.5 else float("nan")
        print(f"| {t[k]:.2f} | {yaw[k]:+.1f}° | {pads(1)} ({N[k, 1].sum():.1f}) | {tilt[k, 1, 0]:+.1f} / {tilt[k, 1, 1]:+.1f}° | "
              f"{pads(0)} ({N[k, 0].sum():.1f}) | {tilt[k, 0, 0]:+.1f} / {tilt[k, 0, 1]:+.1f}° | "
              f"{'–' if math.isnan(rl) else f'{rl:.2f}'} | {z['tau_c'][k]:+.3f} | {z['pitch'][k]:.1f}° |")
    st, L, tc, Lg = z["s_t"], z["s_L"], z["s_tau_c"], z["s_Lz_grp"]
    dt = float(z["sim_dt"])
    print("\n| window, s | ∫ floor yaw torque about CoM, N m s | ΔL_z total | Δ upper body | Δ L leg | Δ R leg | mean torque, N m |")
    print("|---|---|---|---|---|---|---|")
    for a, b in ((2.40, 2.62), (2.62, 2.80), (2.80, 3.02), (3.02, 3.30), (3.30, 3.62)):
        i = (st >= a) & (st < b)
        i0, i1 = int(np.argmax(st >= a)), int(np.argmax(st >= b))
        print(f"| {a:.2f}–{b:.2f} | {tc[i].sum() * dt:+.4f} | {L[i1, 2] - L[i0, 2]:+.4f} | {Lg[i1, 0] - Lg[i0, 0]:+.4f} | "
              f"{Lg[i1, 1] - Lg[i0, 1]:+.4f} | {Lg[i1, 2] - Lg[i0, 2]:+.4f} | {tc[i].mean():+.3f} |")
    i = int(np.argmax(st >= 2.80))
    print(f"\nat 2.80 s: L_z {L[i, 2]:.4f} kg m²/s, torso yaw rate {z['s_torso_wz'][i]:.2f} rad/s, feet "
          f"{z['s_foot_wz'][i][0]:.2f} / {z['s_foot_wz'][i][1]:.2f} rad/s -> I_zz {L[i, 2] / z['s_torso_wz'][i]:.4f} kg m²")
    # the moment about the stance (R) toe pad of the L foot's contact forces
    P, F, Nn = z["s_P"], z["s_F"], z["s_N"]
    print("\n| t, s | L foot force (fwd / left), N | L slip speed, mm/s | its moment about the R toe pad, N m |")
    print("|---|---|---|---|")
    for tt in (2.68, 2.70, 2.72, 2.76, 2.80, 2.84):
        i = int(np.argmax(st >= tt))
        yw = z["s_torso_yaw"][i]
        c, s = math.cos(yw), math.sin(yw)
        p = P[i, 1, 6]
        m = sum((P[i, 0, j] - p)[0] * F[i, 0, j, 1] - (P[i, 0, j] - p)[1] * F[i, 0, j, 0] for j in range(8) if Nn[i, 0, j] > 0)
        Fl = F[i, 0].sum(0)
        v = max((np.linalg.norm(z["s_V"][i, 0, j]) for j in range(8) if Nn[i, 0, j] > 0), default=0.0)
        print(f"| {tt:.2f} | {c * Fl[0] + s * Fl[1]:+.2f} / {-s * Fl[0] + c * Fl[1]:+.2f} | {1000 * v:.0f} | {m:+.3f} |")


def _arm_rows(rows):
    G = defaultdict(list)
    for r in rows:
        run, scen, seed, arm, n = r["tag"].split("|")
        G[(run, scen, arm)].append(r)
    return G


def cf():
    rows = jl("cf.jsonl") + jl("cf2.jsonl") + [r for r in jl("solver.jsonl") if "|707|" in r["tag"]] + \
        [r for r in jl("mask.jsonl") if "|707|" in r["tag"]]
    G = _arm_rows([r for r in rows if r["tag"].count("|") == 4])
    arms = []
    for (run, scen, arm) in G:
        if arm not in arms:
            arms.append(arm)
    runs = ("robot_v9_walk_r6_labc_s128r24d1", "robot_v9_walk_r6_labc_s1_s128r24d2")
    print("| change (seed 707, one at a time) | s84 d1 line_1m: falls of 4 | its largest 0.4 s yaw swings | lean 1.4–1.6 s | "
          "s85 d2 line_1m: falls of 4 | its yaw swings | lean | push_gauntlet falls (d1 / d2) |")
    print("|---" * 8 + "|")
    for arm in arms:
        cells = []
        for run in runs:
            rs = sorted(G.get((run, "line_1m", arm), []), key=lambda r: r["nseed"])
            if not rs:
                cells += ["–", "–", "–"]
                continue
            cells += [f"{sum(r['fell'] for r in rs)}", " ".join(f"{r.get('spin04_deg', 0):+.0f}" for r in rs),
                      f"{rs[0].get('lean_14_16_deg', float('nan')):.1f}°"]
        pg = [G.get((run, "push_gauntlet", arm), []) for run in runs]
        pcell = " / ".join(str(sum(r["fell"] for r in p)) if p else "–" for p in pg)
        print(f"| {arm} | " + " | ".join(cells) + f" | {pcell} |")
    # push vs line identity
    n_same = n = 0
    for (run, scen, arm), rs in G.items():
        if scen != "push_gauntlet":
            continue
        lr = {r["nseed"]: r for r in G.get((run, "line_1m", arm), [])}
        for r in rs:
            if r["nseed"] in lr and r["fell"]:
                n += 1
                n_same += abs(lr[r["nseed"]]["t_end"] - r["t_end"]) < 1e-9
    print(f"\npush_gauntlet falls at the same tick as the line_1m episode with the same seed and arm: {n_same} of {n}")


def _yaw_pre(path):
    z = np.load(path)
    t, q = z["t"], z["base"]
    yaw = np.degrees(np.unwrap(z["yaw"]))
    upz = 1 - 2 * (q[:, 4] ** 2 + q[:, 5] ** 2)
    tilt = np.degrees(np.arccos(np.clip(upz, -1, 1)))
    n = len(t)
    k0 = max(0, n - 1 - 75)
    over = np.flatnonzero(tilt[k0:] > 20)
    k1 = k0 + (int(over[0]) if len(over) else n - 1 - k0)
    return float(np.max(np.abs(yaw[k0:k1 + 1] - yaw[k0]))), float(t[k1])


def sample():
    R = jl("sample.jsonl")
    D = json.load(open(os.path.join(B, "draws_line_64.json")))
    print("| subject | seed | fall, s | yaw excursion, last 1.5 s | ... before the tilt passes 20° | largest 0.4 s swing "
          "(of it on a foot in contact) | stance foot, pads | lean 1.4–1.6 s | L / R ankle offset | R hip pitch offset | "
          "torso kg | floor μ |")
    print("|---" * 12 + "|")
    for who, lab in (("r6", "R6 s84 d1"), ("v3", "v3, zero action")):
        for r in sorted([r for r in R if r["tag"].startswith(who) and r["fell"]], key=lambda r: r["seed"]):
            s = r["seed"]
            e, _ = _yaw_pre(os.path.join(B, "sample", f"{who}_line_{s}.npz"))
            d = D[str(s)]
            zd = d["zero_deg"]
            print(f"| {lab} | {s} | {r['t_fall']:.2f} | {r['yaw_exc_last15_deg']:.0f}° | {e:.0f}° | "
                  f"{r['spin04_deg']:+.0f}° ({r['spin04_slip_deg']:+.0f}°) | {r.get('spin04_stance')} "
                  f"{'+'.join(r.get('spin04_pads_used') or []) or 'airborne'} | {r.get('lean_14_16_deg', float('nan')):.1f}° | "
                  f"{zd['L_ankle']:+.2f} / {zd['R_ankle']:+.2f} | {zd['R_hip_pitch']:+.2f} | {d['torso_kg']:.2f} | "
                  f"{d['floor_mu']:.2f} |")
    for who in ("r6", "v3"):
        rs = [r for r in R if r["tag"].startswith(who)]
        nf = [r for r in rs if not r["fell"] and abs(r.get("spin04_deg", 0)) > 30]
        fails = defaultdict(int)
        for r in rs:
            m = r["metrics"]
            if r["verdict"] == "PASS":
                fails["pass"] += 1
            elif r["fell"]:
                fails["fell"] += 1
            elif math.isnan(m["time_to_1m"]):
                fails["no cross"] += 1
            elif m["time_to_1m"] > 8:
                fails["t > 8 s"] += 1
            elif m["y_at_cross"] >= 0.15:
                fails["y ≥ 0.15 m"] += 1
            else:
                fails["other"] += 1
        hd = [math.degrees(r["metrics"]["heading_dev"]) for r in rs if not r["fell"] and not math.isnan(r["metrics"]["time_to_1m"])]
        print(f"\n{who}: falls {sum(r['fell'] for r in rs)} of {len(rs)}; non-fallers with a 0.4 s yaw swing > 30°: "
              f"{len(nf)}; line_1m outcomes {dict(fails)}; heading at the 1 m line, median {np.median(hd):.0f}°")


def _drift_stats(rs):
    nf = [r for r in rs if not r["fell"]]
    pm = np.array([abs(r["walk_dyaw_per_m"]) for r in nf if r.get("walk_dyaw_per_m") is not None])
    wd = np.array([r["walk_dyaw_deg"] for r in nf])
    ws = np.array([r["walk_slip_deg"] for r in nf])
    st = np.array([r["stop_dyaw_2s_deg"] for r in nf if "stop_dyaw_2s_deg" in r])
    ss = np.array([r["stop_slip_2s_deg"] for r in nf if "stop_dyaw_2s_deg" in r])
    return (f"{sum(r['fell'] for r in rs)} | {pm.mean():.1f} / {np.median(pm):.1f} | {wd.mean():+.1f} ({int((wd > 0).sum())} of "
            f"{len(wd)} left) | {np.sum(ws * wd) / np.sum(wd * wd):.2f} | {np.abs(st).mean():.1f} / "
            f"{np.median(np.abs(st)):.1f} | {np.sum(ss * st) / np.sum(st * st):.2f} | "
            f"{np.mean([r['walk_singlepad_share'] for r in rs if r.get('walk_singlepad_share') is not None]):.2f} |")


def drift():
    R = jl("sample.jsonl")
    S = jl("solver.jsonl")
    M = jl("mask.jsonl")
    for who in ("r6", "v3"):
        r = [x for x in R if x["tag"] == f"{who}|line_1m|107"][0]
        print(f"{who} seed 107: walking {r['walk_t0']:.2f}–{r['walk_t1']:.2f} s, {r['walk_dist_m']:.2f} m, yaw "
              f"{r['walk_dyaw_deg']:+.1f}° (supporting feet turning on the floor {r['walk_slip_deg']:+.1f}°, airborne "
              f"{r['walk_air_deg']:+.1f}°); after the stop, 2 s: {r.get('stop_dyaw_2s_deg', float('nan')):+.1f}° (slip "
              f"{r.get('stop_slip_2s_deg', float('nan')):+.1f}°); fell {r['fell']}; hip yaw mean L / R "
              f"{r['walk_hipyaw_mean_deg'][0]:+.2f} / {r['walk_hipyaw_mean_deg'][1]:+.2f}°")
    print("\n| subject (line_1m, seeds 100 i + 7) | falls | abs yaw per metre walked, mean / median, deg | signed yaw while "
          "walking, mean deg | share of it with the supporting foot turning | abs yaw in the 2 s after the stop, mean / "
          "median | share slip | single-pad share of loaded foot-ticks |")
    print("|---" * 8 + "|")
    for who, lab in (("r6", "R6 s84 d1"), ("v3", "v3 zero action")):
        print(f"| {lab}, 16 seeds | " + _drift_stats([r for r in R if r["tag"].startswith(who) and r["seed"] < 1600]))
        print(f"| {lab}, 64 seeds | " + _drift_stats([r for r in R if r["tag"].startswith(who)]))
        for arm, alab in (("noslip10", "noslip 10"), ("ell_imp10", "elliptic, impratio 10")):
            print(f"| {lab}, 16 seeds, {alab} | " + _drift_stats([r for r in S if r["tag"].startswith(who + "|")
                                                                   and r["tag"].endswith(arm)]))
    for name, lab in (("hy", "hip yaw"), ("roll", "hip + ankle roll"), ("pitch", "hip pitch + knee + ankle")):
        print(f"| R6 s84 d1, 16 seeds, residual's {lab} held at 0 | " +
              _drift_stats([r for r in M if r["tag"].startswith("r6|") and r["tag"].endswith("mask_" + name)]))
    # where the supporting-foot slip happens
    print("\n| subject, 15 non-falling seeds of 16 | state | time walking, s | foot yaw slip while walking, deg | rate, deg/s |")
    print("|---|---|---|---|---|")
    for who in ("r6", "v3"):
        tot = defaultdict(lambda: [0.0, 0])
        for r in R:
            if not r["tag"].startswith(who) or r["seed"] >= 1600 or r["fell"]:
                continue
            z = np.load(os.path.join(B, "sample", f"{who}_line_{r['seed']}.npz"))
            fy = np.unwrap(z["foot_yaw"], axis=0)
            con, N, cmd = z["con"], z["N"], z["cmd"][:, 0]
            dfy = np.diff(fy, axis=0)
            both = con[1:] & con[:-1]
            k = both.sum(1)
            sl = np.where(k > 0, (dfy * both).sum(1) / np.maximum(k, 1), 0.0)
            npad = ((N[1:] > 0.05).sum(2) * both).sum(1)
            walk = cmd[1:] > 0.05
            for nm, m in (("single support, 1 pad", (k == 1) & (npad == 1)), ("single support, 2 pads", (k == 1) & (npad == 2)),
                          ("single support, 3+ pads", (k == 1) & (npad >= 3)), ("double support", k == 2)):
                tot[nm][0] += float(np.degrees(sl[m & walk].sum()))
                tot[nm][1] += int((m & walk).sum())
        for nm, (s, n) in tot.items():
            print(f"| {who} | {nm} | {n * 0.02:.1f} | {s:+.1f} | {s / max(n * 0.02, 1e-9):+.2f} |")
    print()
    for who in ("r6", "v3"):
        rs = [r for r in R if r["tag"].startswith(who) and not r["fell"]]
        A = np.array([r["walk_hipyaw_act_mean"] for r in rs]) * 0.15 * 180 / math.pi
        H = np.array([r["walk_hipyaw_mean_deg"] for r in rs])
        wd = np.array([r["walk_dyaw_deg"] for r in rs])
        print(f"{who}: residual hip yaw mean L {A[:, 0].mean():+.2f} R {A[:, 1].mean():+.2f} deg; joint hip yaw mean L "
              f"{H[:, 0].mean():+.2f} R {H[:, 1].mean():+.2f}; rank corr of walking yaw with R - L hip yaw "
              f"{np.corrcoef(np.argsort(np.argsort(wd)), np.argsort(np.argsort(H[:, 1] - H[:, 0])))[0, 1]:+.2f} (n {len(rs)})")


def bench():
    rows = json.load(open(os.path.join(B, "bench.json")))
    print("| contact solver | bench yaw test: grip at 7.5 N, N m (bench ≤ 0.10–0.15) | Coulomb bound | creep: feet yaw "
          "rate under a steady torso torque of 0.05 / 0.1 / 0.2 / 0.4 N m, deg/s |")
    print("|---|---|---|---|")
    for r in rows:
        cr = " / ".join(f"{r['creep'][k]['feet_deg_per_s'][0]:+.3f}" for k in ("0.05", "0.1", "0.2", "0.4"))
        print(f"| {r['solver']} | {r['yaw_tau_7p5']:.3f} | {r['yaw_coulomb_7p5']:.3f} | {cr} |")


def main():
    which = sys.argv[1] if len(sys.argv) > 1 else "all"
    for nm, fn in (("draws", draws), ("spin", spin), ("cf", cf), ("sample", sample), ("drift", drift), ("bench", bench)):
        if which in (nm, "all"):
            print(f"\n## {nm}\n")
            fn()


if __name__ == "__main__":
    main()
