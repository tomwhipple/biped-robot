"""The track gait on the torso v9 body (#362): which `track_host.py` parameters its first march should use.

    python track_gait_v9.py validate [--body legs] [--out F]      # the November walks again, robot against simulator
    python track_gait_v9.py sweep --amps 1.0,1.05 --T 4 ...        # settings x the robustness set (ROBUST), CPU only
    python track_gait_v9.py show F [F ...]                         # the table of saved sweeps

Every cell is the plan `track_host.py` would send (its plan(), frame for frame, lift gate on) through the firmware's own
player, trim and gate (sil_gait.run) into the plant. The numbers read off a cell:
  verdict   ok | fell | timeout (the lift gate ended the track) | stop (track_host's stop rule: a lean of more than 14 deg
            toward the swing foot or 6 deg outward, or the firmware's abort) | nolift (a swing foot stayed down)
  out, in, fore, aft   the smallest angle left before the capture point passes that edge of the stance sole
            (sil_gait.Margins), deg, over all steps
  lean_in, lean_out    the largest of the firmware's own per-step TS leans: what the robot prints
The record: docs/design-v6/2026-12-30-track-gait-v9.md."""
from __future__ import annotations

import argparse
import contextlib
import glob
import io
import itertools
import json
import os
import re
import sys
from concurrent.futures import ProcessPoolExecutor

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
os.environ.setdefault("JAX_PLATFORMS", "cpu")

PLAY = "grade+play_L_hip=6,play_R_hip=8,play_L_ankle=3,play_R_ankle=0"
SAG = "grade+sag_L=6.4,sag_R=2.9"
# the plants the November walks were replayed on (footoff_sag.PLANTS): three models of one reading
MODELS = {"play": PLAY, "inset": PLAY + ",sole_in_L=8,sole_in_R=-12", "sag": SAG}
STOP_IN, STOP_OUT = 14.0, 6.0        # track_host's --stop-lean / --stop-out defaults


def _sag(left, right, *terms):
    return ",".join([f"grade+sag_L={left:g},sag_R={right:g}", *terms])


def robust():
    """{name: (plant spec, extra loop delay ms)}: the robustness set, one thing off nominal at a time, on the foot-off
    sag plant, plus the other two models of the roll yield and the sag's ends in all four side combinations."""
    s = {"nominal": (SAG, 0.0), "play": (PLAY, 0.0), "inset": (MODELS["inset"], 0.0)}
    for a, b in itertools.product((1.5, 9.6), repeat=2):
        s[f"sag {a:g}/{b:g}"] = (_sag(a, b), 0.0)
    for name, term in (("torso -25%", "torso=0.75"), ("torso +25%", "torso=1.25"), ("CoM 15 left", "com_y=0.015"),
                       ("CoM 15 right", "com_y=-0.015"), ("CoM 15 fwd", "com_x=0.015"), ("CoM 15 back", "com_x=-0.015"),
                       ("mu 0.3", "mu=0.3"), ("mu 0.8", "mu=0.8")):
        s[name] = (SAG + "," + term, 0.0)
    for j in ("L_hip_roll", "R_hip_roll", "L_ankle_roll", "R_ankle_roll", "L_ankle", "R_ankle", "L_hip_pitch",
              "R_hip_pitch"):
        for v in (2, -2):
            s[f"zero {j} {v:+d}"] = (f"{SAG},zoff_{j}={v}", 0.0)
    s["zero both ankles +2"] = (SAG + ",zoff_L_ankle=2,zoff_R_ankle=2", 0.0)
    s["zero both ankles -2"] = (SAG + ",zoff_L_ankle=-2,zoff_R_ankle=-2", 0.0)
    s["delay 60 ms"] = (SAG, 60.0)
    return s


ROBUST = robust()


def make_plan(c):
    """track_host.plan() for a cell's settings (its parser's defaults where the cell says nothing)."""
    import track_host as H
    kind, stride = c.get("dir", "march"), c.get("stride")
    cmd = H.preset_cmd(kind, stride, None) if stride else None
    opt = {k: c[k] for k in ("td_pause", "settle", "ss_s", "shift_s", "raise_s", "move_s", "lower_s", "pre_hike", "h",
                             "k_ds", "pelvis_x", "drop", "yaw_trim") if c.get(k) is not None}
    return H.plan(c["T"], c["steps"], kind, seeds=tuple(c["seed"]), amp=tuple(c["amp"]), cmd=cmd, lift_gate=True,
                  ankle_ff=tuple(c.get("ff", (2.0, 2.0))), swing_tilt=c.get("tilt", 0.0), **opt)


def verdict(r):
    if r["fell"]:
        return "fell"
    if r["gate"]["timeouts"]:
        return "timeout"
    if r["aborts"] or any(x["lean_in"] > STOP_IN or x["lean_out"] > STOP_OUT for x in r["reports"]):
        return "stop"
    return "ok" if r["lifts"] == len(r["phases"]) and r["done"] else "nolift"


def cell(c):
    """One run. c: plan settings + body, plant (a spec), delay, stall. -> c with what came out."""
    import sil_gait as G
    out = dict(c)
    try:
        with contextlib.redirect_stdout(io.StringIO()):
            pl = make_plan(c)
            r = G.run(c["T"], c.get("dir", "march"), c["plant"], c.get("delay", 0.0), seed=pl["args"]["seeds"],
                      model="dwell", lift_gate=True, track=(pl["sway"], pl["frames"]), body=c.get("body", "v9"),
                      stall=c.get("stall"), margins=True)
    except Exception as e:  # noqa: BLE001
        return dict(out, verdict="error", error=repr(e)[:300])
    mg = [m for m in r["margins"] if "in" in m]
    low = {k: min((m[k] for m in mg if k in m), default=None) for k in ("out", "in", "fore", "aft", "out_static",
                                                                        "in_static", "fore_static", "aft_static")}
    tau = {}
    for m in mg:
        for j, v in m["tau"].items():
            tau[j] = max(tau.get(j, 0.0), v)
    n = len(r["phases"])
    return dict(out, verdict=verdict(r), fell=r["fell"], fall_dir=r["fall_dir"], t_fall=r["t_fall"], n=n,
                peak_tilt=r["peak_tilt"], holds=r["gate"]["holds"], held_ms=r["gate"]["held_ms"],
                clear=min((p["clr_max_mm"] for p in r["phases"]), default=0.0), learned=r["learned"], xy=r["xy_end"],
                yaw=r["yaw_end"], steps_ts=[{k: round(x[k], 1) if isinstance(x[k], float) else x[k] for k in
                                             ("stance", "lean_in", "lean_out", "e_mid", "T_mid", "hike_mid", "aborted")}
                                            for x in r["reports"]],
                per_step=[{k: round(m[k], 1) for k in ("out", "in", "fore", "aft")} | {"stance": m["stance"]}
                          for m in mg], tau={j: round(v, 2) for j, v in tau.items()}, **low)


def run_cells(cells, workers):
    with ProcessPoolExecutor(workers) as ex:
        return list(ex.map(cell, cells, chunksize=2))


# ------------------------------------------------------------------------------------------------
# the November walks
# ------------------------------------------------------------------------------------------------
VARM = dict(td_pause=0.3, settle=0.1, shift_s=1.3, raise_s=0.77, move_s=0.45, lower_s=0.55)
NOTES = [("tdp03", dict(td_pause=0.3)), ("varM", VARM), ("ss12", dict(ss_s=1.2)), ("raise042", dict(raise_s=0.42)),
         ("quicklift", dict(raise_s=0.42, pre_hike=(5.2, 3.4)))]
SKIP = ("learn", "push", "seq", "diag", "shift12", "to_fix")      # a flag the log does not carry, or a hand on the robot


def november():
    """The fixed walks of 2026-11-12 to 11-16 whose settings are known: [(stamp, note, cell settings, robot steps)].
    The logs are host files on mira (not in git), newest checkout first; the timing flags come from the run's note."""
    seen = {}
    for p in sorted(glob.glob(os.path.expanduser("~/code/robot*/experiments/roll-balance/results/track_202611*.jsonl"))):
        seen.setdefault(os.path.basename(p)[6:21], p)
    out = []
    for stamp, p in sorted(seen.items()):
        with open(p) as f:
            rows = [json.loads(x) for x in f if x.strip()]
        sm = rows[-1] if rows else {}
        note = sm.get("note") or ""
        if not sm.get("steps") or "args" not in sm or sm.get("cmd_walk") or any(k in note for k in SKIP):
            continue
        a = sm["args"]
        m = re.fullmatch(r"(\w+)(?: \(stride (\d+) mm\))?", a["dir"])
        if not m or a.get("model") != "dwell" or a.get("k_ds"):
            continue
        seeds = [float(r["cmd"].split()[-1]) for r in rows if str(r.get("cmd", "")).startswith("trim T ")][:2]
        stride = float(m[2]) if m[2] else None
        c = dict(T=a["T"], dir=m[1], stride=stride, steps=a["steps"], amp=a["amp"],
                 ff=a.get("ankle_ff", (0.0, 0.0)), pelvis_x=a.get("pelvis_x", "mid"),    # before 19:10 there was neither
                 seed=seeds or [5.2, 3.4],
                 tilt=0.0 if not stride or stride < 30 else (5.0 if stride > 43 else 3.0))
        for key, kw in NOTES:
            if key in note:
                c.update(kw)
        out.append((stamp, note, c, sm["steps"]))
    return out


TIP = 7.0            # deg: the track's own tip line (README)


def validate(body, workers):
    runs = november()
    key = lambda c: json.dumps(c, sort_keys=True)  # noqa: E731
    uniq = {key(c): c for _, _, c, _ in runs}
    cells = [dict(c, plant=spec, body=body, model=name, id=k) for k, c in uniq.items() for name, spec in MODELS.items()]
    rows = run_cells(cells, workers)
    return dict(body=body, sim=rows, robot=[dict(stamp=s, note=n, id=key(c), cell=c, steps=st) for s, n, c, st in runs])


def show_validation(d):
    med = lambda v: sorted(v)[len(v) // 2] if v else float("nan")  # noqa: E731
    by = {}
    for r in d["robot"]:
        by.setdefault(r["id"], []).append(r)
    sim = {(r["id"], r["model"]): r for r in d["sim"]}
    print("| walk | robot: runs, tips L / R of steps, median in/out L, R | " + " | ".join(MODELS) + " |")
    tot = {m: [[], []] for m in MODELS}
    for k, rs in sorted(by.items(), key=lambda kv: (kv[1][0]["cell"]["T"], kv[0])):
        c = rs[0]["cell"]
        extra = {x: c[x] for x in ("td_pause", "ss_s", "raise_s", "settle") if c.get(x) is not None}
        name = f"{c['dir']}{'' if not c['stride'] else ' %g' % c['stride']} T{c['T']:g} k{c['amp'][0]:g}/{c['amp'][1]:g} " \
               f"ff{c['ff'][0]:g}/{c['ff'][1]:g} {extra or ''}"

        def txt(steps):
            o = []
            for s in "LR":
                x = [y for y in steps if y["stance"] == s]
                t = sum(y["lean_in"] >= TIP for y in x)
                o.append(f"{t}/{len(x)} {med([y['lean_in'] for y in x]):.1f}/{med([y['lean_out'] for y in x]):.1f}")
            return ", ".join(o)
        rob = [y for r in rs for y in r["steps"]]
        cols = []
        for m in MODELS:
            q = sim[(k, m)]
            cols.append(q["verdict"] + " " + txt(q.get("steps_ts", [])))
            for s in "LR":
                a = [y for y in rob if y["stance"] == s and y["lean_in"] < TIP]
                b = [y for y in q.get("steps_ts", []) if y["stance"] == s and y["lean_in"] < TIP]
                if a and b:
                    tot[m][0].append(med([y["lean_in"] for y in b]) - med([y["lean_in"] for y in a]))
                    tot[m][1].append(med([y["lean_out"] for y in b]) - med([y["lean_out"] for y in a]))
        print(f"| {name} | {len(rs)}: {txt(rob)} | " + " | ".join(cols) + " |")
    for m, (a, b) in tot.items():
        rms = lambda v: (sum(x * x for x in v) / max(len(v), 1)) ** 0.5  # noqa: E731
        print(f"{m}: sim - robot on steps that did not tip, per walk and side (n {len(a)}): lean in mean "
              f"{sum(a) / len(a):+.1f} rms {rms(a):.1f}, out mean {sum(b) / len(b):+.1f} rms {rms(b):.1f} deg")


# ------------------------------------------------------------------------------------------------
# the settings
# ------------------------------------------------------------------------------------------------
SET_KEYS = ("dir", "stride", "T", "steps", "amp", "seed", "ff", "h", "tilt", "td_pause", "k_ds", "settle", "shift_s",
            "raise_s", "ss_s", "lower_s", "pre_hike", "stall")


def label(c):
    s = f"{c['dir']}{'' if not c.get('stride') else ' %g' % c['stride']} T{c['T']:g} amp {c['amp'][0]:g},{c['amp'][1]:g} " \
        f"seed {c['seed'][0]:g},{c['seed'][1]:g} ff {c['ff'][0]:g},{c['ff'][1]:g} h {1e3 * (c.get('h') or 0.022):g}"
    return s + "".join(f" {k} {c[k]}" for k in SET_KEYS[8:] if c.get(k))


def show(rows, detail=False):
    by = {}
    for r in rows:
        by.setdefault(json.dumps([r.get(k) for k in SET_KEYS]), []).append(r)
    lines = []
    for rs in by.values():
        ok = [r for r in rs if r["verdict"] == "ok"]
        good = [r for r in rs if r["verdict"] != "error"]
        nan = float("nan")
        if not good:
            lines.append(((-99, 0, 0.0), f"{label(rs[0])}: {rs[0]['error']}"))
            continue
        f = lambda k, q=good, fn=min: fn((r[k] for r in q if r.get(k) is not None), default=nan)  # noqa: E731
        w = {k: min(good, key=lambda r: r[k] if r.get(k) is not None else 99.0) for k in ("out", "in")}
        li = [x["lean_in"] for r in good for x in r["steps_ts"]]
        lo = max((x["lean_out"] for r in good for x in r["steps_ts"]), default=nan)
        nom = [r for r in good if r.get("case") == "nominal"]
        nf = sum(r["verdict"] == "fell" for r in rs)
        lines.append(((-nf, len(ok), f("out")), f"{label(rs[0])}: ok {len(ok)}/{len(rs)} falls {nf} | out {f('out', nom):.1f} worst {f('out'):.1f} "
                     f"({w['out'].get('case')}) | in {f('in', nom):.1f} worst {f('in'):.1f} ({w['in'].get('case')}), static "
                     f"{f('in_static', nom):.1f} / {f('in_static'):.1f} | fore {f('fore'):.1f} aft {f('aft'):.1f} | TS in "
                     f"{max(li, default=nan):.1f} (tips {sum(x >= TIP for x in li)}/{len(li)}) out {lo:.1f} | clear "
                     f"{f('clear'):.0f} mm | holds {sum(r['holds'] > 0 for r in good)}"
                     + "".join(f"\n      {r['verdict']}: {r.get('case')} {r.get('error', '')}" for r in rs
                               if r["verdict"] != "ok" and detail)))
    for _, x in sorted(lines, key=lambda t: t[0]):
        print(x)


def pairs(txt):
    """'1.1,1.2:1.15' -> [(1.1, 1.1), (1.2, 1.15)]: one value for both sides, or L:R."""
    out = []
    for tok in txt.split(","):
        a, _, b = tok.partition(":")
        out.append((float(a), float(b or a)))
    return out


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("what", choices=["validate", "sweep", "show"])
    ap.add_argument("files", nargs="*")
    ap.add_argument("--body", default=None, help="legs | v9 (sil_gait.BODIES; default: validate legs, sweep v9)")
    ap.add_argument("--dir", default="march")
    ap.add_argument("--stride", type=float, default=None)
    ap.add_argument("--T", default="4")
    ap.add_argument("--steps", type=int, default=6)
    ap.add_argument("--amps", default="1.3", help="L:R,... (one value = both sides)")
    ap.add_argument("--seeds", default="5.2:3.4")
    ap.add_argument("--ffs", default="2")
    ap.add_argument("--hs", default="0.022")
    ap.add_argument("--tilts", default="0")
    ap.add_argument("--td-pauses", default="0")
    ap.add_argument("--k-ds", default="0", help="the two-stage shift, L:R,... (0 = off)")
    ap.add_argument("--settles", default="0", help="s; 0 = the schedule's, as for the three below")
    ap.add_argument("--shift-ss", default="0")
    ap.add_argument("--raise-ss", default="0")
    ap.add_argument("--ss-ss", default="0")
    ap.add_argument("--lower-ss", default="0")
    ap.add_argument("--pre-hikes", default="0", help="L:R,... deg (0 = off)")
    ap.add_argument("--stall", default=None, metavar="AFTER_S,MS", help="main's loop stall after each touchdown (0.3,115)")
    ap.add_argument("--cases", default="all", help="all, or a comma list of ROBUST names")
    ap.add_argument("--workers", type=int, default=8)
    ap.add_argument("--detail", action="store_true")
    ap.add_argument("--out")
    a = ap.parse_args(argv)
    if a.what == "show":
        for p in a.files:
            with open(p) as f:
                d = json.load(f)
            if isinstance(d, dict):
                show_validation(d)
            else:
                show(d, a.detail)
        return 0
    if a.what == "validate":
        d = validate(a.body or "legs", a.workers)
        show_validation(d)
    else:
        nums = lambda t: [float(x) for x in t.split(",")]  # noqa: E731
        cases = list(ROBUST) if a.cases == "all" else a.cases.split(",")
        d = []
        grid = dict(T=nums(a.T), amp=pairs(a.amps), seed=pairs(a.seeds), ff=pairs(a.ffs), h=nums(a.hs), tilt=nums(a.tilts),
                    td_pause=nums(a.td_pauses), k_ds=[k if any(k) else None for k in pairs(a.k_ds)],
                    pre_hike=[k if any(k) else None for k in pairs(a.pre_hikes)],
                    **{k: [x or None for x in nums(v)] for k, v in (("settle", a.settles), ("shift_s", a.shift_ss),
                                                                    ("raise_s", a.raise_ss), ("ss_s", a.ss_ss),
                                                                    ("lower_s", a.lower_ss))})
        for vals in itertools.product(*grid.values()):
            for case in cases:
                spec, delay = ROBUST[case]
                d.append(dict(zip(grid, vals), dir=a.dir, stride=a.stride, steps=a.steps, plant=spec, delay=delay, case=case,
                              body=a.body or "v9", stall=tuple(nums(a.stall)) if a.stall else None))
        d = run_cells(d, a.workers)
        show(d, a.detail)
    if a.out:
        with open(a.out, "w") as f:
            json.dump(d, f)
    return 0


if __name__ == "__main__":
    sys.exit(main())
