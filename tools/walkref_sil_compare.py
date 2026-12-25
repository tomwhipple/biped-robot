#!/usr/bin/env python3
"""The C walking reference in the loop (#417): the deploy candidate on the CPU referee env with its walk_ref
computed by the firmware's C port (firmware/host/build/libwalkref_sil.so, walkref_sil.cpp) instead of
sim/walk_ref_analytic.py, against the same episodes with the Python reference. Everything else is the
referee's (the Python policy, the env's observation, the residual map, the `measured` servo chain).

Per episode: fell (and when), travel (forward / lateral in the start heading's frame), time upright and
wall triggers; and, along the C-driven trajectory, the Python reference run in the shadow on the same
inputs: the largest |q_C - q_Py| and the ticks whose branches differ (walkref.h kFlag*).

    E="CUDA_VISIBLE_DEVICES= JAX_PLATFORMS=cpu MUJOCO_GL=egl"
    make -C firmware/host walkref-sil
    env $E .venv/bin/python tools/walkref_sil_compare.py [--scen probe:0.12,probe:0.24,lab_wander] [--n 8]
        [--workers 8] [--run cf7_r7_labc_s128r24d1] [--out OUT.jsonl]
"""
import argparse
import ctypes
import importlib.util
import json
import math
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(HERE)
for p in (os.path.join(ROOT, "sim", "mjx"), os.path.join(ROOT, "sim"), ROOT):
    if p not in sys.path:
        sys.path.insert(0, p)

import numpy as np  # noqa: E402

LIB = os.path.join(ROOT, "firmware", "host", "build", "libwalkref_sil.so")
RUN = "cf7_r7_labc_s128r24d1"


def _gold():
    spec = importlib.util.spec_from_file_location("gen_walkref_golden", os.path.join(HERE, "gen_walkref_golden.py"))
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod


class CRef:
    """the C port through ctypes, one state buffer"""

    def __init__(self, path=LIB):
        self.lib = ctypes.CDLL(path)
        L = self.lib
        assert L.walkref_sil_abi() == 1
        L.walkref_sil_tick.argtypes = [ctypes.c_void_p, ctypes.POINTER(ctypes.c_float), ctypes.c_float,
                                       ctypes.c_double, ctypes.POINTER(ctypes.c_float),
                                       ctypes.POINTER(ctypes.c_float), ctypes.POINTER(ctypes.c_uint16)]
        L.walkref_sil_reset.argtypes = [ctypes.c_void_p]
        self.st = ctypes.create_string_buffer(L.walkref_sil_state_size() + 16)
        self.q = (ctypes.c_float * 12)()
        self.diag = (ctypes.c_float * 3)()
        self.flags = ctypes.c_uint16()
        self.reset()

    def reset(self):
        self.lib.walkref_sil_reset(self.st)

    def tick(self, in18, freq, dt):
        a = np.ascontiguousarray(in18, np.float32)
        self.lib.walkref_sil_tick(self.st, a.ctypes.data_as(ctypes.POINTER(ctypes.c_float)), ctypes.c_float(freq),
                                  ctypes.c_double(dt), self.q, self.diag, ctypes.byref(self.flags))
        return np.array(self.q, float), np.array(self.diag, float), int(self.flags.value)


_POL = {}


def episode(job):
    scen, seed, mode, run, chain = job
    os.chdir(os.path.join(ROOT, "sim", "mjx"))
    import paths
    import eval_precision as EP
    import walk_ref_analytic as WRA
    from walker_env import deploy_gait_hz
    G = _gold()
    rd = os.path.join(ROOT, "sim", "runs", run)
    cfg = json.load(open(os.path.join(rd, "config.json")))
    xml = paths.resolve_plant(cfg["xml_path"])
    if scen.startswith("probe:"):
        v = float(scen[6:])
        sched = [(1.0, (0.0, 0.0, 0.0)), (11.0, (v, 0.0, 0.0))]
        secs, factory, extra = 11.0, G.sched_factory(sched), None
    else:
        secs, factory, _ = EP._registry(gait_hz=deploy_gait_hz(cfg))[scen]
        extra = EP.ENV_EXTRA.get(scen)
    env = EP.make_env(cfg, secs, False, xml, extra=extra, servo_chain=chain)
    na = env.action_space.shape[0]
    if run not in _POL:
        _POL[run] = EP.load_policy(rd, env.observation_space.shape[0], na)
    pol = _POL[run]
    cref = CRef() if mode == "c" else None
    stats = dict(dq=0.0, branch=0, ticks=0, trig=0)
    shadow = {}
    start = {}
    orig_reset = env.reset

    def reset(*a, **kw):
        r = orig_reset(*a, **kw)
        if cref is not None:
            cref.reset()
        shadow["s"] = WRA.wref_init(n=WRA.wref_n(env._wr_K))
        d = env.data
        start.update(xy=d.qpos[:2].copy(), yaw=math.atan2(2 * (d.qpos[3] * d.qpos[6] + d.qpos[4] * d.qpos[5]),
                                                          1 - 2 * (d.qpos[5] ** 2 + d.qpos[6] ** 2)))
        return r
    env.reset = reset
    orig_wref = WRA.wref_step

    def wref(K, s, cmd3, phase, freq, up, gyro, dt, feedback=False, xp=np, arm=None, legerr=None):
        in18 = np.concatenate([np.asarray(cmd3, float), [phase], up, gyro, np.asarray(arm)[:2], legerr])
        in32 = in18.astype(np.float32)
        s_prev = shadow["s"]
        # the Python on the same (float32-rounded) inputs: in the py mode it drives, in the c mode it shadows
        sn, q_py = orig_wref(K, s_prev, in32[0:3].astype(float), float(in32[3]), float(np.float32(freq)),
                             in32[4:7].astype(float), in32[7:10].astype(float), dt, True,
                             arm=np.array([in32[10], in32[11], 0.0, 0.0], float), legerr=in32[12:18].astype(float))
        shadow["s"] = sn
        fl_py = G.flags_of(K, in32[None], s_prev[None], np.asarray(sn)[None], dt)[0]
        if np.asarray(sn)[WRA.WREF_N + 1] == WRA.react_len(K):
            stats["trig"] += 1
        stats["ticks"] += 1
        if cref is None:
            return sn, q_py
        q_c, _, fl_c = cref.tick(in32, float(np.float32(freq)), dt)
        stats["dq"] = max(stats["dq"], float(np.abs(q_c - q_py).max()))
        stats["branch"] += int(fl_c != int(fl_py))
        return sn, q_c
    WRA.wref_step = wref
    act = lambda obs: np.asarray(pol(obs), np.float32)      # noqa: E731
    try:
        res = EP.run_one(env, act, factory, int(seed), False, float(env._nominal_h), float(env.model.body_mass.sum()))
    finally:
        WRA.wref_step = orig_wref
        env.reset = orig_reset
    d = env.data.qpos[:2] - start["xy"]
    c, s_ = math.cos(start["yaw"]), math.sin(start["yaw"])
    t_up = res["heights"][-1][0] if res.get("heights") else 0.0
    return dict(scen=scen, seed=int(seed), mode=mode, fell=bool(res["fell"]), t_up=round(float(t_up), 2),
                fwd=round(float(c * d[0] + s_ * d[1]), 3), lat=round(float(-s_ * d[0] + c * d[1]), 3),
                triggers=stats["trig"], ticks=stats["ticks"], dq_shadow=stats["dq"], branch_ticks=stats["branch"])


def main(argv=None):
    from multiprocessing import Pool
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("--scen", default="probe:0.12,probe:0.24,lab_wander")
    ap.add_argument("--n", type=int, default=8)
    ap.add_argument("--workers", type=int, default=8)
    ap.add_argument("--run", default=RUN)
    ap.add_argument("--chain", default="measured")
    ap.add_argument("--out", default=None)
    a = ap.parse_args(argv)
    if not os.path.exists(LIB):
        raise SystemExit(f"{LIB} is missing: make -C firmware/host walkref-sil")
    jobs = [(sc, 100 * i + 7, m, a.run, a.chain) for sc in a.scen.split(",") for i in range(a.n) for m in ("py", "c")]
    rows = []
    with Pool(min(a.workers, len(jobs))) as pool:
        for r in pool.imap(episode, jobs):
            rows.append(r)
            print(json.dumps(r), flush=True)
    if a.out:
        with open(a.out, "w") as f:
            for r in rows:
                f.write(json.dumps(r) + "\n")
    print()
    print(f"{'scenario':<12} {'mode':<4} {'falls':>5} {'fwd m (mean)':>12} {'lat m':>7} {'t_up s':>7} {'triggers':>8} "
          f"{'max|dq| shadow':>15} {'branch ticks':>12}")
    for sc in a.scen.split(","):
        for m in ("py", "c"):
            rs = [r for r in rows if r["scen"] == sc and r["mode"] == m]
            print(f"{sc:<12} {m:<4} {sum(r['fell'] for r in rs):>5} {np.mean([r['fwd'] for r in rs]):>12.3f} "
                  f"{np.mean([r['lat'] for r in rs]):>7.3f} {np.mean([r['t_up'] for r in rs]):>7.1f} "
                  f"{sum(r['triggers'] for r in rs):>8} {max(r['dq_shadow'] for r in rs):>15.2e} "
                  f"{sum(r['branch_ticks'] for r in rs):>12}")
        pr = {r["seed"]: r for r in rows if r["scen"] == sc and r["mode"] == "py"}
        cr = {r["seed"]: r for r in rows if r["scen"] == sc and r["mode"] == "c"}
        dif = [abs(pr[k]["fwd"] - cr[k]["fwd"]) for k in pr if k in cr]
        same = sum(pr[k]["fell"] == cr[k]["fell"] for k in pr if k in cr)
        print(f"{'':<12} per seed: fall outcome equal on {same}/{len(pr)}, |fwd_py - fwd_c| max {max(dif):.3f} m, "
              f"median {float(np.median(dif)):.3f} m")
    return 0


if __name__ == "__main__":
    sys.exit(main())
