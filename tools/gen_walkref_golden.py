#!/usr/bin/env python3
"""Golden traces for the firmware walking reference (firmware/components/walkref, #417).

Closed-loop referee episodes on the CPU env (eval_precision.make_env, the deploy candidate's config, the
`measured` servo chain), each tick's reference call captured where the env makes it
(walk_ref_analytic.wref_step, patched), then replayed through the Python controller from the stand on the
captured inputs rounded to float32 -- exactly what the C test feeds the C port -- to give the expected
outputs. Both the closed-loop and the replayed outputs are compared here (the replay must reproduce the
episode: same branches, float32-input-sized differences), the residual map against the env's own
_action_to_ctrl, and the result is written as one little-endian binary file the host test reads.

    E="CUDA_VISIBLE_DEVICES= JAX_PLATFORMS=cpu MUJOCO_GL=egl"
    env $E .venv/bin/python tools/gen_walkref_golden.py scan --n 24          # lab_wander seeds with a wall trigger
    env $E .venv/bin/python tools/gen_walkref_golden.py record              # writes firmware/host/vectors/walkref_golden.bin
    env $E .venv/bin/python tools/gen_walkref_golden.py check               # re-derive the expected outputs from the file

The candidate's run directory (RUN, default cf7_r7_labc_s128r24d1: robot_v9_walk_r7_labc_s128r24d1 on analytic7)
must be under sim/runs/ (gitignored; a read-only copy of config.json and params.pkl is enough). `check` needs
neither the run nor the plant: it is what tests/test_walkref_firmware.py runs.

File format (all little-endian):
  header   8 s magic b"WREFGLD1", u32 n_episodes, u32 n_in (18), f64 dt, f32 react_len
  episode  32 s name (NUL padded), u32 n_ticks, u32 has_action, f32 freq, u32 seed,
           f32 in[n][18]       cmd vx vy wz, phase, up xyz, gyro xyz, shoulder L R, legerr (L hip_pitch,
                               knee, ankle, R hip_pitch, knee, ankle = goal - reading, rad)
           f32 action[n][12]   (has_action) the policy's raw action
           f32 q[n][12]        the reference (replay)
           f32 target[n][12]   (has_action) the residual map's target (replay)
           f32 diag[n][3]      h, reaction timer, rock_hat (replay, after the tick)
           u16 flags[n]        walkref.h kFlag* bits 0..7, bit 8 the right foot in swing
           (padded to 4 bytes)
"""
import argparse
import json
import math
import os
import struct
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(HERE)
for p in (os.path.join(ROOT, "sim", "mjx"), os.path.join(ROOT, "sim"), ROOT):
    if p not in sys.path:
        sys.path.insert(0, p)

import numpy as np  # noqa: E402

OUT = os.path.join(ROOT, "firmware", "host", "vectors", "walkref_golden.bin")
RUN = "cf7_r7_labc_s128r24d1"
CHAIN = "measured"
N_IN = 18
MAGIC = b"WREFGLD1"

# name: (schedule [(t_end s, (vx, vy, wz))] or a referee scenario, seed, zero action?, sets, truncate)
#   truncate "trigger+S": end the episode S s after the first wall trigger (keeps the file small)
EPISODES = (
    ("z_stand", [(4.0, (0.0, 0.0, 0.0))], 7, True, (), None),
    ("z_start_walk_stop_012", [(1.0, (0, 0, 0)), (6.0, (0.12, 0, 0)), (8.0, (0, 0, 0))], 107, True, (), None),
    ("p_start_walk_stop_012", [(1.0, (0, 0, 0)), (6.0, (0.12, 0, 0)), (8.0, (0, 0, 0))], 107, False, (), None),
    ("p_walk_024", [(1.0, (0, 0, 0)), (5.0, (0.24, 0, 0))], 207, False, (), None),
    ("p_sidestep_L", [(1.0, (0, 0, 0)), (5.0, (0, 0.08, 0))], 307, False, (), None),
    ("p_turn_cap", [(1.0, (0, 0, 0)), (5.0, (0, 0, 0.6))], 407, False, (), None),
    ("z_wander_touch", "lab_wander", None, True, (), "trigger+3.5"),
    ("p_wander_touch", "lab_wander", None, False, (), "trigger+3.5"),
    ("z_rock4", [(1.0, (0, 0, 0)), (5.0, (0.12, 0, 0))], 507, True, ("rock=4",), None),
    ("p_rock4", [(1.0, (0, 0, 0)), (5.0, (0.12, 0, 0))], 507, False, ("rock=4",), None),
)
# the lab_wander seed (`scan --n 16`, 2026-12-24, seeds 100 i + 7: wall triggers on 9 of 16 at the zero action
# and 11 of 16 with the policy; 207 triggers under both, first at 7.2 s / 11.5 s, no fall)
WANDER_SEED = {"z_wander_touch": 207, "p_wander_touch": 207}


def sched_factory(sched):
    def build():
        ev = {}

        def ctrl(t, gt, ev):
            c = next((c for te, c in sched if t < te - 1e-9), sched[-1][1])
            return (float(c[0]), float(c[1]), float(c[2]), 1, 0)
        return ctrl, ev

    def evaluate(rows, ev, fell, N, shared):
        return dict(success=not fell, metrics={}, headline="")
    return build, evaluate


def _apply_rock(env, v):
    """walk_v9_onset's rock=X: the pitch-chain offsets moved so that the per-leg torso tilt's half
    difference is X deg, a third each over hip pitch, knee and ankle, the lean kept"""
    nm = env._servo_names
    zd = {n: math.degrees(env._zero_off[i]) for i, n in enumerate(nm)}
    tl = [-(zd[f"{s_}_ankle"] - zd[f"{s_}_knee"] + zd[f"{s_}_hip_pitch"]) for s_ in "LR"]
    dl = float(v) - 0.5 * (tl[0] - tl[1])
    for s_, sg in (("L", 1.0), ("R", -1.0)):
        for j, js in (("ankle", -1.0), ("knee", 1.0), ("hip_pitch", -1.0)):
            env._zero_off[nm.index(f"{s_}_{j}")] += math.radians(sg * js * dl / 3.0)


_POL = {}


def run_episode(name, spec, seed, zero, sets, run=RUN, chain=CHAIN):
    """one closed-loop episode; returns the captured per-tick record"""
    os.chdir(os.path.join(ROOT, "sim", "mjx"))
    import paths
    import eval_precision as EP
    import walk_ref_analytic as WRA
    from walker_env import deploy_gait_hz
    rd = os.path.join(ROOT, "sim", "runs", run)
    cfg = json.load(open(os.path.join(rd, "config.json")))
    if zero:
        EP.apply_walk_ref_replay(cfg, cfg["walk_ref"], True)
    xml = paths.resolve_plant(cfg["xml_path"])
    if isinstance(spec, str):
        secs, factory, _ = EP._registry(gait_hz=deploy_gait_hz(cfg))[spec]
        extra = EP.ENV_EXTRA.get(spec)
    else:
        secs, factory, extra = spec[-1][0], sched_factory(spec), None
    env = EP.make_env(cfg, secs, False, xml, extra=extra, servo_chain=chain)
    na = env.action_space.shape[0]
    if zero:
        pol = None
    else:
        if run not in _POL:
            _POL[run] = EP.load_policy(rd, env.observation_space.shape[0], na)
        pol = _POL[run]
    rec = dict(inp=[], act=[], q=[], s=[], tgt_env=[], freq=[])
    cur = {}

    def act(obs):
        a = np.zeros(na, np.float32) if pol is None else np.asarray(pol(obs), np.float32)
        cur["a"] = a
        return a

    orig_reset = env.reset

    def reset(*a, **kw):
        r = orig_reset(*a, **kw)
        for st in sets:
            k, _, v = st.partition("=")
            if k == "rock":
                _apply_rock(env, v)
            else:
                raise SystemExit(f"unknown set {st}")
        return r
    env.reset = reset
    orig_wref = WRA.wref_step

    def wref(K, s, cmd3, phase, freq, up, gyro, dt, feedback=False, xp=np, arm=None, legerr=None):
        sn, q = orig_wref(K, s, cmd3, phase, freq, up, gyro, dt, feedback, xp, arm, legerr)
        if not (feedback and arm is not None and legerr is not None):
            raise SystemExit("the env called the reference without the feedback, the arm or the leg errors")
        rec["inp"].append(np.concatenate([np.asarray(cmd3, float), [phase], up, gyro, np.asarray(arm)[:2],
                                          legerr]))
        rec["freq"].append(float(freq))
        rec["q"].append(np.asarray(q, float).copy())
        rec["s"].append(np.asarray(sn, float).copy())
        return sn, q
    orig_a2c = env._action_to_ctrl

    def a2c(action):
        t = orig_a2c(action)
        rec["tgt_env"].append(np.asarray(t, float).copy())
        rec["act"].append(np.asarray(cur["a"], np.float32).copy())
        return t
    env._action_to_ctrl = a2c
    WRA.wref_step = wref
    try:
        res = EP.run_one(env, act, factory, int(seed), False, float(env._nominal_h),
                         float(env.model.body_mass.sum()))
    finally:
        WRA.wref_step = orig_wref
        env.reset = orig_reset
        env._action_to_ctrl = orig_a2c
    K = dict(env._wr_K)
    assert list(env._act_names) == list(WRA.LEG_JOINTS)
    out = dict(name=name, seed=int(seed), zero=bool(zero), fell=bool(res["fell"]), dt=float(env.control_dt),
               K=K, scale=np.asarray(env._wr_scale, float) * np.ones(na), lo=np.asarray(env._lo, float),
               hi=np.asarray(env._hi, float), **{k: np.asarray(v) for k, v in rec.items()})
    return out


def replay(K, inp32, dt, freq):
    """the Python controller from the stand on float32-rounded inputs: (q (n, 12), state (n, 29))"""
    import walk_ref_analytic as WRA
    s = WRA.wref_init(n=WRA.wref_n(K))
    qs, ss = [], []
    x = inp32.astype(np.float64)
    for row in x:
        s, q = WRA.wref_step(K, s, row[0:3], float(row[3]), float(freq), row[4:7], row[7:10], dt, True,
                             arm=np.array([row[10], row[11], 0.0, 0.0]), legerr=row[12:18])
        qs.append(np.asarray(q, float))
        ss.append(np.asarray(s, float))
    return np.array(qs), np.array(ss)


def flags_of(K, inp, s_prev, s, dt):
    """walkref.h's kFlag* from the Python state before / after each tick (the C port's own definitions)"""
    import walk_ref_analytic as WRA
    n = len(inp)
    react_len = WRA.react_len(K)
    f = np.zeros(n, np.uint16)
    mv = WRA.is_moving(K, inp[:, 0:3].astype(np.float64))
    f |= mv.astype(np.uint16) << 0
    f |= (s[:, 1] > 0.0).astype(np.uint16) << 1
    f |= (s[:, 1] > 0.5).astype(np.uint16) << 2
    nw = WRA.WREF_N
    f |= (s[:, nw + 1] == react_len).astype(np.uint16) << 3
    f |= (s[:, nw + 1] > 0.0).astype(np.uint16) << 4
    ts = s[:, 28]
    standing = ts > 0.0
    f |= standing.astype(np.uint16) << 5
    f |= (standing & (ts >= K["cal_t0"] - 0.5 * dt)).astype(np.uint16) << 6
    sw, _ = WRA.swing_u(K, inp[:, 3].astype(np.float64))
    f |= sw[:, 0].astype(np.uint16) << 7
    f |= sw[:, 1].astype(np.uint16) << 8
    return f


def combine(q, a, scale, lo, hi):
    """walker_env._action_to_ctrl under walk_ref_residual with walk_ref_residual_pitch (float32 scale)"""
    a = np.clip(np.asarray(a, np.float32), -1.0, 1.0)
    return np.clip(q + scale.astype(np.float32) * a, lo, hi)


def _job(a):
    name, spec, seed, zero, sets, trunc = a
    return run_episode(name, spec, seed, zero, sets)


def cmd_scan(args):
    from multiprocessing import Pool
    seeds = [100 * i + 7 for i in range(args.n)]
    jobs = []
    for zero in (True, False):
        for sd in seeds:
            jobs.append((("z" if zero else "p") + f"_wander_{sd}", "lab_wander", sd, zero, (), None))
    import walk_ref_analytic as WRA
    with Pool(args.workers) as pool:
        for r in pool.imap(_job, jobs):
            nw = WRA.WREF_N
            tm = r["s"][:, nw + 1]
            trig = np.flatnonzero(tm == WRA.react_len(r["K"]))
            t0 = (trig[0] * r["dt"]) if len(trig) else None
            print(f"{r['name']:<16} ticks {len(tm):5d} fell {r['fell']!s:<5} triggers {len(trig):3d} first "
                  f"{t0 if t0 is None else round(t0, 2)}", flush=True)


def trim(r, trunc):
    if not trunc:
        return r
    import walk_ref_analytic as WRA
    kind, _, sec = trunc.partition("+")
    assert kind == "trigger"
    trig = np.flatnonzero(r["s"][:, WRA.WREF_N + 1] == WRA.react_len(r["K"]))
    if not len(trig):
        raise SystemExit(f"{r['name']}: no wall trigger (pick another seed with `scan`)")
    n = min(len(r["q"]), int(trig[0]) + int(round(float(sec) / r["dt"])) + 1)
    out = dict(r)
    for k in ("inp", "act", "q", "s", "tgt_env", "freq"):
        out[k] = r[k][:n]
    return out


def build_episode(r):
    """(the record to write, the report row)"""
    import walk_ref_analytic as WRA
    K, dt = r["K"], r["dt"]
    freq = r["freq"]
    assert np.all(freq == freq[0]), "the gait frequency changed within an episode"
    inp32 = r["inp"].astype(np.float32)
    q_rp, s_rp = replay(K, inp32, dt, float(np.float32(freq[0])))
    s_prev_cl = np.vstack([WRA.wref_init(n=WRA.wref_n(K))[None], r["s"][:-1]])
    s_prev_rp = np.vstack([WRA.wref_init(n=WRA.wref_n(K))[None], s_rp[:-1]])
    fl_cl = flags_of(K, r["inp"], s_prev_cl, r["s"], dt)
    fl_rp = flags_of(K, inp32, s_prev_rp, s_rp, dt)
    act = r["act"]
    tgt_rp = combine(q_rp, act, r["scale"], r["lo"], r["hi"])
    tgt_cl = combine(r["q"], act, r["scale"], r["lo"], r["hi"])
    nw = WRA.WREF_N
    diag = np.stack([s_rp[:, nw], s_rp[:, nw + 1], s_rp[:, 27]], axis=-1)
    row = dict(name=r["name"], seed=r["seed"], ticks=len(q_rp), fell=r["fell"], freq=float(freq[0]),
               cl_vs_rp_q=float(np.abs(q_rp - r["q"]).max()),
               branch_cl_vs_rp=int(np.count_nonzero(fl_cl != fl_rp)),
               env_combine_vs_formula=float(np.abs(tgt_cl - r["tgt_env"]).max()),
               triggers=int(np.count_nonzero(fl_rp & (1 << 3))),
               cal_ticks=int(np.count_nonzero(fl_rp & (1 << 6))),
               rock_hat_deg=float(np.degrees(s_rp[:, 27]).max() if np.abs(s_rp[:, 27]).max() == s_rp[:, 27].max()
                                  else np.degrees(s_rp[:, 27]).min()),
               h_max=float(s_rp[:, nw].max()))
    ep = dict(name=r["name"], seed=r["seed"], freq=np.float32(freq[0]), has_action=not r["zero"], inp=inp32,
              act=act.astype(np.float32), q=q_rp.astype(np.float32), tgt=tgt_rp.astype(np.float32),
              diag=diag.astype(np.float32), flags=fl_rp.astype(np.uint16))
    return ep, row


def write(path, eps, dt, react_len):
    b = bytearray()
    b += MAGIC + struct.pack("<IIdf", len(eps), N_IN, dt, react_len)
    for e in eps:
        n = len(e["q"])
        nm = e["name"].encode()
        assert len(nm) < 32
        b += nm.ljust(32, b"\0") + struct.pack("<IIfI", n, int(e["has_action"]), float(e["freq"]), int(e["seed"]))
        b += e["inp"].astype("<f4").tobytes()
        if e["has_action"]:
            b += e["act"].astype("<f4").tobytes()
        b += e["q"].astype("<f4").tobytes()
        if e["has_action"]:
            b += e["tgt"].astype("<f4").tobytes()
        b += e["diag"].astype("<f4").tobytes()
        b += e["flags"].astype("<u2").tobytes()
        while len(b) % 4:
            b += b"\0"
    with open(path, "wb") as f:
        f.write(bytes(b))
    return len(b)


def read(path):
    b = open(path, "rb").read()
    assert b[:8] == MAGIC, "not a walkref golden file"
    n_ep, n_in, dt, react_len = struct.unpack_from("<IIdf", b, 8)
    off = 8 + struct.calcsize("<IIdf")
    eps = []
    for _ in range(n_ep):
        name = b[off:off + 32].rstrip(b"\0").decode()
        n, has, freq, seed = struct.unpack_from("<IIfI", b, off + 32)
        off += 32 + 16

        def take(shape, dtype):
            nonlocal off
            cnt = int(np.prod(shape))
            a = np.frombuffer(b, dtype=dtype, count=cnt, offset=off).reshape(shape)
            off += a.nbytes
            return a
        e = dict(name=name, seed=seed, freq=freq, has_action=bool(has), inp=take((n, n_in), "<f4"))
        e["act"] = take((n, 12), "<f4") if has else np.zeros((n, 12), np.float32)
        e["q"] = take((n, 12), "<f4")
        e["tgt"] = take((n, 12), "<f4") if has else None
        e["diag"] = take((n, 3), "<f4")
        e["flags"] = take((n,), "<u2")
        off = (off + 3) // 4 * 4
        eps.append(e)
    assert off == len(b), "trailing bytes"
    return dict(dt=dt, react_len=react_len, episodes=eps)


def cmd_record(args):
    from multiprocessing import Pool
    import walk_ref_analytic as WRA
    jobs = []
    for name, spec, seed, zero, sets, trunc in EPISODES:
        sd = seed if seed is not None else args.wander_seed_z if zero else args.wander_seed_p
        jobs.append((name, spec, sd, zero, sets, trunc))
    with Pool(min(args.workers, len(jobs))) as pool:
        recs = pool.map(_job, jobs)
    eps, rows = [], []
    for (name, spec, sd, zero, sets, trunc), r in zip(jobs, recs):
        r = trim(r, trunc)
        e, row = build_episode(r)
        eps.append(e)
        rows.append(row)
    dt = recs[0]["dt"]
    K = recs[0]["K"]
    size = write(args.out, eps, dt, float(WRA.react_len(K)))
    print(f"wrote {args.out}: {size} bytes, {sum(len(e['q']) for e in eps)} ticks")
    for row in rows:
        print(json.dumps(row))
    # the file reads back to what was written
    g = read(args.out)
    for e, e2 in zip(eps, g["episodes"]):
        assert np.array_equal(e["q"], e2["q"]) and np.array_equal(e["flags"], e2["flags"])


def cmd_check(args):
    """re-derive the expected outputs from the file's inputs with today's Python (no plant, no run)"""
    import walk_ref_analytic as WRA
    g = read(args.out)
    K = WRA.load_consts(WRA.WALK_REF_V7)
    K["stand_band"] = 0.05
    worst = 0.0
    bad = 0
    for e in g["episodes"]:
        q, s = replay(K, e["inp"], g["dt"], float(e["freq"]))
        s_prev = np.vstack([WRA.wref_init(n=WRA.wref_n(K))[None], s[:-1]])
        fl = flags_of(K, e["inp"], s_prev, s, g["dt"])
        d = float(np.abs(q.astype(np.float32) - e["q"]).max())
        worst = max(worst, d)
        nb = int(np.count_nonzero(fl != e["flags"]))
        bad += nb
        print(f"{e['name']:<24} ticks {len(q):5d}  |q - file| {d:.3g}  flag mismatches {nb}")
    print(f"worst {worst:.3g}, flag mismatches {bad}")
    return 0 if worst == 0.0 and bad == 0 else 1


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    sub = ap.add_subparsers(dest="cmd", required=True)
    s = sub.add_parser("scan")
    s.add_argument("--n", type=int, default=16)
    s.add_argument("--workers", type=int, default=8)
    r = sub.add_parser("record")
    r.add_argument("--out", default=OUT)
    r.add_argument("--workers", type=int, default=8)
    r.add_argument("--wander-seed-z", type=int, default=WANDER_SEED["z_wander_touch"])
    r.add_argument("--wander-seed-p", type=int, default=WANDER_SEED["p_wander_touch"])
    c = sub.add_parser("check")
    c.add_argument("--out", default=OUT)
    a = ap.parse_args(argv)
    if a.cmd == "scan":
        return cmd_scan(a)
    if a.cmd == "record":
        return cmd_record(a)
    return cmd_check(a)


if __name__ == "__main__":
    sys.exit(main() or 0)
