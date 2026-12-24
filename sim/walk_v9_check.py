"""#417 Visual check of a v9 walking policy: run ONE referee episode (scenario, seed) with the servo chain,
store the per-tick state, then render contact sheets / close sequences / reels from the stored state (CPU llvmpipe).

usage (worktree root, CUDA_VISIBLE_DEVICES= JAX_PLATFORMS=cpu MUJOCO_GL=egl):
  .venv/bin/python sim/walk_v9_check.py run RUN SCENARIO SEED OUT.npz [--chain measured] [--xml bimo_biped_v6ar_meas_sole.xml]
  .venv/bin/python sim/walk_v9_check.py sheet OUT.npz SHEET.png [--view side|front34] [-n 16] [--t0 S --t1 S]
  .venv/bin/python sim/walk_v9_check.py close OUT.npz SHEET.png --t0 S [--view side] [--span 1.4 --every 0.08]
  .venv/bin/python sim/walk_v9_check.py reel OUT.npz REEL.mp4 [--views side,front34] [--fps 25]
  .venv/bin/python sim/walk_v9_check.py trace OUT.npz     (numbers only: no image is made or opened)
"""
import argparse
import json
import math
import os
import sys

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
for p in (os.path.join(ROOT, "sim", "mjx"), os.path.join(ROOT, "sim"), ROOT):
    sys.path.insert(0, p)
import numpy as np  # noqa: E402

TILE = (480, 360)
DIST, ELEV, LOOK_Z = 1.15, -14.0, 0.22
ROOM_ELEV = -28.0
VIEWS = {"side": 90.0, "front34": 135.0}


def cmd_run(a):
    os.chdir(os.path.join(ROOT, "sim", "mjx"))
    import paths
    import eval_precision as EP
    from walker_env import deploy_gait_hz
    rd = os.path.join(ROOT, "sim", "runs", a.run)
    cfg = json.load(open(os.path.join(rd, "config.json")))
    reg = EP._registry(gait_hz=deploy_gait_hz(cfg))
    secs, factory, _ = reg[a.scenario]
    env = EP.make_env(cfg, secs, False, paths.resolve_plant(a.xml), extra=EP.ENV_EXTRA.get(a.scenario),
                      servo_chain=a.chain)
    act = EP.load_policy(rd, env.observation_space.shape[0], env.action_space.shape[0])
    m = env.model
    log = dict(qpos=[], mocap=[], hits=[], sole=[], R=[], con=[], cmd=[])
    ids = {}
    if a.scenario.startswith("lab_"):
        ids = EP._world_ids(env)
    orig = EP.Driver.step

    def step(self, cmd):
        out = orig(self, cmd)
        d = env.data
        log["qpos"].append(d.qpos.copy())
        if m.nmocap:
            log["mocap"].append(d.mocap_pos.copy())
        hit = set()
        for i in range(d.ncon):
            c = d.contact[i]
            for g1, g2 in ((c.geom1, c.geom2), (c.geom2, c.geom1)):
                if g1 in ids and g2 not in ids and g2 != 0:
                    hit.add(ids[g1])
        log["hits"].append(sorted(hit))
        log["sole"].append(np.concatenate([d.geom_xpos[g] for g in env._sole_gids]))
        log["R"].append(d.xmat[env._torso_bid].copy())
        log["con"].append(env._foot_contacts())
        log["cmd"].append(np.asarray(cmd, float))
        return out
    EP.Driver.step = step
    r = EP.run_one(env, act, factory, a.seed, False, float(env._nominal_h), float(m.body_mass.sum()))
    rows = r.get("trace_rows")
    np.savez_compressed(
        a.out, qpos=np.array(log["qpos"]), mocap=np.array(log["mocap"]), sole=np.array(log["sole"]),
        R=np.array(log["R"]), con=np.array(log["con"], bool), cmd=np.array(log["cmd"]),
        hits=np.array(json.dumps(log["hits"])), dt=float(env.control_dt), z0=float(getattr(env, "_sole_z0", 0.0)),
        verdict="PASS" if r["success"] else "FAIL", headline=r.get("headline") or "", fell=bool(r["fell"]),
        scenario=a.scenario, seed=a.seed, run=a.run, xml=a.xml, chain=a.chain,
        metrics=np.array(json.dumps({k: float(v) for k, v in (r.get("metrics") or {}).items()})))
    print(json.dumps(dict(scenario=a.scenario, seed=a.seed, verdict="PASS" if r["success"] else "FAIL",
                          headline=r.get("headline"), fell=bool(r["fell"]), n=len(log["qpos"]),
                          model=os.path.join(ROOT, a.xml))))
    del rows, ids
    return env


def load(path):
    z = np.load(path, allow_pickle=False)
    return {k: z[k] for k in z.files}


class Rig:
    """the renderer + camera for one stored episode"""

    def __init__(self, z, size=TILE):
        import mujoco
        self.mujoco = mujoco
        os.chdir(os.path.join(ROOT, "sim", "mjx"))
        import paths
        import eval_precision as EP
        from walker_env import deploy_gait_hz
        cfg = json.load(open(os.path.join(ROOT, "sim", "runs", str(z["run"]), "config.json")))
        reg = EP._registry(gait_hz=deploy_gait_hz(cfg))
        secs = reg[str(z["scenario"])][0]
        env = EP.make_env(cfg, secs, False, paths.resolve_plant(str(z["xml"])),
                          extra=EP.ENV_EXTRA.get(str(z["scenario"])), servo_chain=str(z["chain"]))
        env.reset(seed=int(z["seed"]))
        self.env, self.m, self.z = env, env.model, z
        m = self.m
        m.vis.global_.offwidth = max(int(m.vis.global_.offwidth), size[0])
        m.vis.global_.offheight = max(int(m.vis.global_.offheight), size[1])
        m.stat.extent = max(float(m.stat.extent), 4.0)
        m.vis.quality.shadowsize = 8192
        self.d = mujoco.MjData(m)
        self.tb = env._torso_bid
        self.size = size
        self.opt = mujoco.MjvOption()
        self.opt.geomgroup[:] = 0
        self.opt.geomgroup[:3] = 1
        self.r = mujoco.Renderer(m, size[1], size[0])
        self.room = str(z["scenario"]).startswith("lab_")
        self.last_off = None
        self.fixed = None       # a world heading (deg): the camera does not follow the torso yaw

    def heading(self, k):
        if self.fixed is not None:
            return self.fixed
        R = self.z["R"][k].reshape(3, 3)
        fx, fy = R[0, 0], R[1, 0]
        if math.hypot(fx, fy) < 0.3:
            fx, fy = R[1, 1], -R[0, 1]
        return math.degrees(math.atan2(fy, fx))

    def frame(self, k, view, dist=DIST, smooth=None):
        mj = self.mujoco
        d, m = self.d, self.m
        d.qpos[:] = self.z["qpos"][k]
        if m.nmocap and len(self.z["mocap"]):
            d.mocap_pos[:] = self.z["mocap"][k]
        mj.mj_forward(m, d)
        com = d.subtree_com[m.body_rootid[self.tb]]
        cam = mj.MjvCamera()
        cam.type = mj.mjtCamera.mjCAMERA_FREE
        cam.distance, cam.elevation = dist, ELEV
        h = self.heading(k) + VIEWS[view]
        # smooth the heading (the walk wobbles the torso yaw a little): average over +-5 ticks
        if smooth:
            lo, hi = max(0, k - smooth), min(len(self.z["qpos"]) - 1, k + smooth)
            hs = [self.heading(j) for j in range(lo, hi + 1)]
            ref = hs[len(hs) // 2]
            h = ref + float(np.mean([(x - ref + 180.0) % 360.0 - 180.0 for x in hs])) + VIEWS[view]
        cam.lookat[:] = [com[0], com[1], LOOK_Z]
        if self.room:
            # in the room a wall or a table can sit between the camera and the robot: keep the preferred side
            # when its line of sight is free, else the nearest free azimuth (hysteresis: the last one first)
            cam.elevation = ROOM_ELEV
            offs = [self.last_off] if self.last_off is not None else []
            offs += [0, 45, -45, 90, -90, 135, -135, 180]
            for off in offs:
                az = h + off
                f = np.array([math.cos(math.radians(az)) * math.cos(math.radians(ROOM_ELEV)),
                              math.sin(math.radians(az)) * math.cos(math.radians(ROOM_ELEV)),
                              math.sin(math.radians(ROOM_ELEV))])
                pnt = np.array([com[0], com[1], LOOK_Z]) - 0.3 * f
                gid = np.zeros(1, np.int32)
                dd = mj.mj_ray(m, d, pnt, -f, None, 1, -1, gid)
                if dd < 0 or dd > dist - 0.3 + 0.15:
                    h = az
                    self.last_off = off
                    break
        cam.azimuth = h
        self.r.update_scene(d, camera=cam, scene_option=self.opt)
        return self.r.render().copy()


def _font(size):
    from PIL import ImageFont
    for p in ("/usr/share/fonts/truetype/dejavu/DejaVuSans-Bold.ttf",):
        if os.path.exists(p):
            return ImageFont.truetype(p, size)
    return ImageFont.load_default()


def label(img, txt):
    from PIL import Image, ImageDraw
    im = Image.fromarray(img)
    dr = ImageDraw.Draw(im)
    f = _font(18)
    bb = dr.textbbox((6, 4), txt, font=f)
    dr.rectangle((bb[0] - 4, bb[1] - 3, bb[2] + 4, bb[3] + 3), fill=(255, 255, 255))
    dr.text((6, 4), txt, fill=(0, 0, 0), font=f)
    return np.asarray(im)


def make_sheet(frames, cols, out, title=""):
    from PIL import Image, ImageDraw
    h, w = frames[0].shape[:2]
    rows = -(-len(frames) // cols)
    head = 30 if title else 0
    sh = Image.new("RGB", (cols * w, rows * h + head), (255, 255, 255))
    if title:
        ImageDraw.Draw(sh).text((8, 6), title, fill=(0, 0, 0), font=_font(16))
    for i, f in enumerate(frames):
        sh.paste(Image.fromarray(f), ((i % cols) * w, head + (i // cols) * h))
    os.makedirs(os.path.dirname(os.path.abspath(out)), exist_ok=True)
    sh.save(out)


def cmd_sheet(a):
    z = load(a.npz)
    rig = Rig(z)
    rig.fixed = a.fixed
    dt, n = float(z["dt"]), len(z["qpos"])
    k0 = int(round((a.t0 or 0.0) / dt))
    k1 = n - 1 if a.t1 is None else min(n - 1, int(round(a.t1 / dt)))
    idx = np.linspace(k0, k1, a.n).round().astype(int)
    fr = [label(rig.frame(int(k), a.view, smooth=4), f"t {k * dt:5.2f} s") for k in idx]
    title = f"{z['run']} {z['scenario']} s{int(z['seed'])} {z['chain']} {a.view} {z['verdict']} {z['headline']}"
    make_sheet(fr, 4, a.out, "" if a.notitle else title)
    print(a.out, "t =", [round(float(k * dt), 2) for k in idx])


def cmd_close(a):
    z = load(a.npz)
    rig = Rig(z, size=(400, 300))
    rig.fixed = a.fixed
    dt = float(z["dt"])
    step = max(1, int(round(a.every / dt)))
    k0 = int(round(a.t0 / dt))
    idx = [k for k in range(k0, min(len(z["qpos"]), k0 + int(round(a.span / dt)) + 1), step)]
    fr = []
    for k in idx:
        cl, cr = z["con"][k]
        fr.append(label(rig.frame(k, a.view, dist=0.8, smooth=4),
                        f"t {k * dt:5.2f} {'L' if cl else '-'}{'R' if cr else '-'}"))
    make_sheet(fr, 6, a.out, f"{z['scenario']} s{int(z['seed'])} {a.view} every {step * dt * 1000:.0f} ms (L/R = foot down)")
    print(a.out, len(idx), "frames", idx[0] * dt, "->", idx[-1] * dt)


def cmd_reel(a):
    import imageio
    z = load(a.npz)
    rig = Rig(z)
    dt = float(z["dt"])
    n = len(z["qpos"])
    every = max(1, int(round(1.0 / a.fps / dt)))
    w = imageio.get_writer(a.out, fps=a.fps, codec="libx264", quality=8, macro_block_size=2)
    cnt = 0
    for v in a.views.split(","):
        for k in list(range(0, n, every)) + ([n - 1] if (n - 1) % every else []):
            w.append_data(label(rig.frame(k, v, smooth=4),
                                f"{z['scenario']} s{int(z['seed'])} {v} t {k * dt:5.2f} s {z['verdict']}"))
            cnt += 1
    w.close()
    print(a.out, cnt, "frames", f"{cnt / a.fps:.1f} s")


def _wrap(x):
    return (x + math.pi) % (2 * math.pi) - math.pi


def cmd_trace(a):
    z = load(a.npz)
    dt = float(z["dt"])
    q = z["qpos"]
    n = len(q)
    t = (np.arange(n) + 1) * dt
    qw = q[:, 3:7]
    yaw = np.array([math.atan2(2 * (w * zz + x * y), 1 - 2 * (y * y + zz * zz)) for w, x, y, zz in qw])
    hits = json.loads(str(z["hits"]))
    out = dict(scenario=str(z["scenario"]), seed=int(z["seed"]), verdict=str(z["verdict"]), headline=str(z["headline"]),
               n_ticks=n, t_end=round(float(t[-1]), 2), fell=bool(z["fell"]))
    first = next((i for i, h in enumerate(hits) if h), None)
    if first is not None:
        out["first_contact_t"] = round(float(t[first]), 2)
        out["first_contact_prims"] = hits[first]
        out["touch_ticks"] = sum(1 for h in hits if h)
        touched = sorted({p for h in hits for p in h})
        out["touched"] = touched
        # contact episodes (runs of consecutive touching ticks)
        eps, cur = [], None
        for i, h in enumerate(hits):
            if h and cur is None:
                cur = [i, i]
            elif h:
                cur[1] = i
            elif cur is not None:
                eps.append(cur)
                cur = None
        if cur:
            eps.append(cur)
        out["contact_episodes"] = [dict(t0=round(float(t[s]), 2), t1=round(float(t[e]), 2), prims=sorted({p for h in hits[s:e + 1] for p in h}))
                                   for s, e in eps][:25]
        # path after the first contact, relative to the heading at that moment
        i0 = first
        h0 = yaw[i0]
        fwd = np.array([math.cos(h0), math.sin(h0)])
        rel = (q[i0:, :2] - q[i0, :2]) @ fwd
        out["after_first_contact"] = dict(
            max_back_m=round(float(-min(0.0, rel.min())), 3), final_along_heading_m=round(float(rel[-1]), 3),
            yaw_turned_deg=round(math.degrees(_wrap(yaw[-1] - h0)), 1),
            yaw_cum_deg=round(math.degrees(float(np.sum(np.diff(np.unwrap(yaw[i0:])))) if n - i0 > 1 else 0.0), 1),
            path_len_m=round(float(np.sum(np.linalg.norm(np.diff(q[i0:, :2], axis=0), axis=1))), 3),
            net_disp_m=round(float(np.linalg.norm(q[-1, :2] - q[i0, :2])), 3))
        ts = [0.5, 1, 2, 3, 5]
        out["samples"] = [dict(after_s=s_, x=round(float(q[min(n - 1, i0 + int(s_ / dt)), 0]), 3),
                               y=round(float(q[min(n - 1, i0 + int(s_ / dt)), 1]), 3),
                               yaw_deg=round(math.degrees(yaw[min(n - 1, i0 + int(s_ / dt))]), 1),
                               cmd=[round(float(c), 2) for c in z["cmd"][min(n - 1, i0 + int(s_ / dt))][:3]]) for s_ in ts]
    out["start_xy_yaw"] = [round(float(q[0, 0]), 3), round(float(q[0, 1]), 3), round(math.degrees(yaw[0]), 1)]
    out["end_xy_yaw"] = [round(float(q[-1, 0]), 3), round(float(q[-1, 1]), 3), round(math.degrees(yaw[-1]), 1)]
    out["end_height_m"] = round(float(q[-1, 2]), 3)
    print(json.dumps(out, indent=1))


def main():
    p = argparse.ArgumentParser()
    sp = p.add_subparsers(dest="cmd", required=True)
    r = sp.add_parser("run")
    r.add_argument("run")
    r.add_argument("scenario")
    r.add_argument("seed", type=int)
    r.add_argument("out")
    r.add_argument("--chain", default="measured")
    r.add_argument("--xml", default="bimo_biped_v6ar_meas_sole.xml")
    for nm in ("sheet", "close", "reel", "trace"):
        s = sp.add_parser(nm)
        s.add_argument("npz")
        if nm != "trace":
            s.add_argument("out")
        if nm in ("sheet", "close"):
            s.add_argument("--view", default="side", choices=tuple(VIEWS))
            s.add_argument("--t0", type=float, default=None)
            s.add_argument("--fixed", type=float, default=None, help="world heading deg for a non-following camera")
        if nm == "sheet":
            s.add_argument("--t1", type=float, default=None)
            s.add_argument("-n", type=int, default=16)
            s.add_argument("--notitle", action="store_true", help="no header line (for the sheets sent to the local vision model)")
        if nm == "close":
            s.add_argument("--span", type=float, default=1.4)
            s.add_argument("--every", type=float, default=0.08)
        if nm == "reel":
            s.add_argument("--views", default="side,front34")
            s.add_argument("--fps", type=int, default=25)
    a = p.parse_args()
    for k in ("out", "npz"):
        if getattr(a, k, None):
            setattr(a, k, os.path.abspath(getattr(a, k)))
    {"run": cmd_run, "sheet": cmd_sheet, "close": cmd_close, "reel": cmd_reel, "trace": cmd_trace}[a.cmd](a)


if __name__ == "__main__":
    main()
