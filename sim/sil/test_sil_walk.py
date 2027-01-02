"""The walk a robot would run, end to end: the v6arwalk profile's firmware (the walking reference, the
residual, the start hold, the fall and flail guards) with its own goal ticks on the plant's servos
(SilActAdapter's direct path). The env goes on computing the reference for itself, for comparison only: a
firmware that does not play it does not walk here.

Each cell runs in one subprocess (sim/sil/harness.py binds to one profile per process). Everything it needs
is committed or built by `make policy`: the run's config and params (firmware/deployed/runs/), its .silw.

By hand, the referee's scenarios on the firmware and on the Python policy (column py):
    .venv/bin/python sim/sil/test_sil_walk.py [--scenes stand_10s,line_1m,turn_180,reversal] [--seeds 8]
        [--column fw,py] [--servo-chain measured] [--ramp] [--heading-hold] [--start-hold 0] [--no-reference]
"""
import argparse
import json
import math
import os
import re
import subprocess
import sys

import pytest

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(os.path.dirname(HERE))
sys.path[:0] = [ROOT, os.path.join(ROOT, "sim"), os.path.join(ROOT, "sim", "mjx"), os.path.join(ROOT, "tools"),
                HERE]
import policy_profile  # noqa: E402

PROFILE = "v6arwalk"
SCENES = ("stand_10s", "line_1m", "turn_180", "reversal")


def run_name():
    txt = open(policy_profile.files(PROFILE)["spec_h"]).read()
    return re.search(r'kRunName\s*=\s*"([^"]+)"', txt).group(1)


def open_all():
    """(harness, library, eval_precision, run config, run directory)"""
    import eval_precision as ep
    import harness as H
    from walker_env import deploy_gait_hz
    run = run_name()
    run_dir = policy_profile.run_inputs(run)
    with open(os.path.join(run_dir, "config.json")) as f:
        cfg = json.load(f)
    subprocess.run(["make", "-s", "-C", os.path.join(ROOT, "firmware", "host"), "sil", f"POLICY={PROFILE}"],
                   check=True, stdout=subprocess.DEVNULL)
    cal = os.path.join(H.CAL_DIR, "cal_nominal.json")
    if not os.path.exists(cal):
        H.write_cal_files()
    silw = os.path.join(policy_profile.files(PROFILE)["weights_dir"], run + ".silw")
    return H, H.SilLib(H.find_lib(), silw, cal, gait_hz=deploy_gait_hz(cfg)), ep, cfg, run_dir


def make_env(ep, cfg, secs, scene=None, chain=None, nominal=False):
    import paths
    return ep.make_env(cfg, secs, nominal, paths.resolve_plant(cfg["xml_path"]), extra=ep.ENV_EXTRA.get(scene),
                       servo_chain=chain)


class _Watched:
    """`act`, keeping what the firmware reports over an episode."""

    def __init__(self, ad, lib):
        self.ad, self.lib = ad, lib
        self.trip_t = None
        self.reaction = 0

    def __call__(self, obs):
        a = self.ad(obs)
        s = self.lib.walk_state()
        self.reaction += s["h"] > 0
        if self.trip_t is None and (s["state"] != "running" or s["recovers"]):
            self.trip_t = round(self.ad.tick * 0.02, 2)
        return a


def episodes(scene, seeds, column="fw", chain=None, ramp=False, heading_hold=False, start_hold=None,
             reference=True, imu_dead=None, imu_frozen=False):
    """[{seed, ok (the referee's verdict), fell, ...}] of one scenario on one column. imu_dead: the IMU stops
    answering at this second; imu_frozen: it repeats its numbers instead (SilActAdapter)."""
    import numpy as np
    H, lib, ep, cfg, run_dir = open_all()
    secs, factory, _ = ep._registry()[scene]
    env = make_env(ep, cfg, secs, scene, chain)
    ep.sil_check_spec(H, env)
    lib.set_ramp(ramp)
    lib.set_heading(heading_hold)
    if start_hold is not None:
        lib.set_start_hold(start_hold)
    act = None if column == "fw" else ep.load_policy(run_dir, env.observation_space.shape[0],
                                                     env.action_space.shape[0])
    out = []
    for seed in seeds:
        if column == "fw":
            ad = H.SilActAdapter(lib, env, log=False, imu_dead=imu_dead, imu_frozen=imu_frozen)
            if not reference:
                # what an image without the reference does: the action over the joints' whole range
                goals = lib.servo_goals

                def plain(t, names, goals=goals):
                    goal, speed = goals(t, names)
                    full = H.action_to_angles(np.array(t.action, dtype=float))
                    for j, n in enumerate(H.SPEC.joint_names):
                        goal[names.index(n)] = full[j]
                    return goal, speed
                ad.lib = _With(lib, servo_goals=plain)
            act = _Watched(ad, lib)
        r = ep.run_one(env, act, factory, seed, False, float(env._nominal_h), 1.0)
        e = dict(scene=scene, column=column, chain=chain or "off", seed=seed, ok=bool(r["success"]),
                 fell=bool(r["fell"]), headline=r["headline"],
                 metrics={k: (None if v is None or v != v else round(float(v), 4))
                          for k, v in r["metrics"].items() if isinstance(v, (int, float, type(None)))},
                 end_s=round(r["heights"][-1][0], 2))
        if column == "fw":
            s = lib.walk_state()
            e.update(state=s["state"], trip=s["trip"], recovers=s["recovers"], trip_t=act.trip_t,
                     reaction_ticks=int(act.reaction), peak_pose_deg=round(s["peak_pose_deg"], 1))
        out.append(e)
    return out


class _With:
    """`lib` with some attributes replaced."""
    def __init__(self, lib, **kw):
        self.__dict__.update(kw, _lib=lib)

    def __getattr__(self, name):
        return getattr(self._lib, name)


def parity(seed=7, seconds=14.0):
    """The firmware against the env's own computation, tick by tick, in closed loop on the plant without
    noise: stand, forward, turn, stop. The env starts its clock where the firmware does (phase 0, the
    deployed rate) and there is no start hold. Returns the largest differences: the phase, the reference
    and the goals actually served, which the env shapes for itself in the shadow (in encoder ticks; after
    the first second, since the two shapers are seeded differently)."""
    import numpy as np
    H, lib, ep, cfg, _ = open_all()
    lib.set_start_hold(0.0)
    env = make_env(ep, cfg, seconds, nominal=True)
    ad = H.SilActAdapter(lib, env, log=False)
    drv = ep.Driver(env, ad, seed, False)
    env._gait_freq, env._gait_phase = lib.gait_hz, 0.0
    env._obs_hist = []
    first = env._obs()
    env._obs_hist = [first.copy() for _ in range(env.obs_hist_len - 1)]
    drv.obs = np.concatenate([first[:H.SPEC.frame_dim]] * H.SPEC.hist_len)
    idx = [env._servo_names.index(n) for n in H.SPEC.joint_names]
    worst = dict(phase=0.0, q_ref=0.0, goal_ticks=0, obs=0.0)
    sent = {}
    real = env.set_firmware_goal

    def keep(goal, speed):
        sent["goal"] = np.array(goal)
        real(goal, speed)
    env.set_firmware_goal = keep
    walked = 0.0
    for k in range(env.max_steps):
        t = k * 0.02
        cmd = (0.12, 0, 0) if 2 <= t < 6 else ((0, 0, 0.4) if 6 <= t < 9 else (0, 0, 0))
        phase = env._gait_phase
        frame = drv.obs[:H.SPEC.frame_dim].copy()
        _, term = drv.step((*cmd, 1, 0))
        fw = lib.walk_state()
        lib_obs = np.asarray(ad._last_targets.obs, dtype=float)[:H.SPEC.frame_dim]
        o = H.SPEC.off["phase"]
        worst["phase"] = max(worst["phase"], abs(math.sin(phase) - lib_obs[o]), abs(math.cos(phase) - lib_obs[o + 1]))
        err = H.obs_block_errors(lib_obs, frame)
        worst["obs"] = max(worst["obs"], max(err[b] for b in ("q", "gyro", "prev_action")))
        worst["q_ref"] = max(worst["q_ref"], float(np.max(np.abs(fw["q_ref"] - env._wr_q))))
        if k >= 50:
            want = env._quant_angle(env._shp_y[2])
            worst["goal_ticks"] = max(worst["goal_ticks"], int(np.rint(
                np.max(np.abs(sent["goal"][idx] - want[idx])) / H.RAD_PER_STEP)))
        walked = max(walked, float(env.data.qpos[0]))
        if term:
            break
    worst.update(ticks=k + 1, fell=bool(term), state=fw["state"], walked=round(walked, 3))
    return worst


def _child(*args):
    try:
        run_name()
    except OSError:
        pytest.skip("build/policy/v6arwalk absent: `make policy`")
    env = dict(os.environ, BIMO_POLICY=PROFILE, SIL_PROFILE=PROFILE, JAX_PLATFORMS="cpu")
    p = subprocess.run([sys.executable, os.path.abspath(__file__), *args], env=env, capture_output=True,
                       text=True, timeout=900)
    assert p.returncode == 0, p.stdout[-2000:] + p.stderr[-4000:]
    return [json.loads(ln[len("RESULT "):]) for ln in p.stdout.splitlines() if ln.startswith("RESULT ")]


def test_every_goal_is_the_envs():
    """The reference to half an encoder tick (0.77 mrad) and every goal to one tick, over a stand, a walk, a
    turn and a stop. The reference is not closer (0.32 mrad) because the env's own reads the attitude from
    qpos and the observation gives it one physics substep older; on equal inputs the two agree to 8e-6 rad
    (firmware/host/test_walkref.cpp)."""
    r, = _child("--parity")
    assert r["ticks"] == 700 and not r["fell"] and r["state"] == "running" and r["walked"] > 0.2, r
    assert r["phase"] < 1e-4 and r["q_ref"] < 7.7e-4 and r["goal_ticks"] <= 1, r


@pytest.mark.parametrize("scene", ("stand_10s", "line_1m"))
def test_the_firmware_walks(scene):
    """With the takeover ramp and the start hold, as on the robot: it stays up and no guard trips."""
    r = _child("--scenes", scene, "--seeds", "2", "--ramp")
    assert len(r) == 2 and all(not e["fell"] and e["state"] == "running" and not e["recovers"] for e in r), r
    assert scene != "stand_10s" or all(e["ok"] for e in r), r


@pytest.mark.parametrize("dead, frozen", ((-1.0, False), (4.0, False), (-1.0, True), (4.0, True)))
def test_a_silent_imu_ends_the_walk(dead, frozen):
    """Before the arm: the first tick is limp. While walking: limp on the first tick past 100 ms, 20 ms later
    when the IMU does not fall silent but repeats its numbers. trip_t is the end of that tick."""
    r = _child("--scenes", "line_1m", "--seeds", "2", "--ramp", f"--imu-dead={dead}", *["--imu-frozen"] * frozen)
    assert len(r) == 2, r
    t = dead + 0.1 + 0.02 * frozen
    for e in r:
        assert e["state"] == "imu_lost" and not e["ok"], r
        assert e["trip_t"] == 0.02 if dead < 0 else t < e["trip_t"] <= t + 0.0401, r


def test_without_the_reference_it_does_not():
    """The path is honest: the same firmware with the action over the full range does not cross the line."""
    r = _child("--scenes", "line_1m", "--seeds", "2", "--no-reference")
    assert len(r) == 2 and not any(e["ok"] for e in r), r


def main():
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("--scenes", default=",".join(SCENES))
    ap.add_argument("--seeds", type=int, default=8)
    ap.add_argument("--column", default="fw")
    ap.add_argument("--servo-chain", default=None)
    ap.add_argument("--ramp", action="store_true")
    ap.add_argument("--heading-hold", action="store_true")
    ap.add_argument("--start-hold", type=float, default=None)
    ap.add_argument("--no-reference", action="store_true")
    ap.add_argument("--parity", action="store_true")
    ap.add_argument("--imu-dead", type=float, default=None)
    ap.add_argument("--imu-frozen", action="store_true")
    a =ap.parse_args()
    if a.parity:
        print("RESULT " + json.dumps(parity()), flush=True)
        return
    for scene in a.scenes.split(","):
        for column in a.column.split(","):
            r = episodes(scene, [100 * i + 7 for i in range(a.seeds)], column, a.servo_chain, a.ramp,
                         a.heading_hold, a.start_hold, not a.no_reference, a.imu_dead, a.imu_frozen)
            for e in r:
                print("RESULT " + json.dumps(e), flush=True)
            print(f"{scene} {column} {a.servo_chain or 'off'}: {sum(e['ok'] for e in r)}/{len(r)} pass, "
                  f"{sum(e['fell'] for e in r)} fell", flush=True)


if __name__ == "__main__":
    main()
