"""The get-up a robot would run, end to end: the firmware of each policy profile that plays a recorded
get-up (v6ar, v6arkneel: its reference, its residual, its phase, its guards) with its own goal ticks on
the plant's servos (SilActAdapter's direct path). Nothing in Python adds the reference or knows the phase,
so a firmware that does not reproduce the motion does not stand up here.

Each cell runs in one subprocess (sim/sil/harness.py binds to one profile per process) on the referee's
own scenario, plant and verdict, with the profile's committed run (firmware/deployed/runs/). ~4 s an
episode.

By hand, the referee's 8 seeds; --run grades another student of the profile's recording, from sim/runs:
    .venv/bin/python sim/sil/test_sil_getup.py --profile v6arkneel [--run <student>] [--column fw,py]
        [--scenes recover_prone_fwd] [--seeds 8] [--ramp] [--heading 2.0] [--servo-chain measured]
        [--push-force 30] [--release 5] [--no-reference] [--parity]
"""
import argparse
import json
import os
import subprocess
import sys

import pytest

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(os.path.dirname(HERE))
sys.path[:0] = [ROOT, os.path.join(ROOT, "sim"), os.path.join(ROOT, "sim", "mjx"), os.path.join(ROOT, "tools")]
import policy_profile  # noqa: E402

SCENES = ("recover_supine_fwd", "recover_prone_fwd")


def config(profile):
    run = policy_profile.read_manifest()[profile][0]
    with open(os.path.join(policy_profile.run_inputs(run), "config.json")) as f:
        return json.load(f)


PROFILES = [p for p in policy_profile.list_profiles() if float(config(p).get("rise_ref_residual") or 0.0) > 0.0]


def open_all(run=None):
    """(harness, library, eval_precision, config, run directory) of the profile this process is bound to
    ($BIMO_POLICY): its committed run, or student `run` of sim/runs on the same firmware."""
    import eval_precision as ep
    from walker_env import deploy_gait_hz
    profile = os.environ["BIMO_POLICY"]
    if run:
        run_dir = os.path.join(ROOT, "sim", "runs", run)
        with open(os.path.join(run_dir, "config.json")) as f:
            cfg = json.load(f)
        H, lib, _ = ep.sil_setup(run, run_dir, verbose=False, profile=profile)
        return H, lib, ep, cfg, run_dir
    import harness as H
    run = policy_profile.read_manifest()[profile][0]
    cfg = config(profile)
    subprocess.run(["make", "-s", "-C", os.path.join(ROOT, "firmware", "host"), "sil", f"POLICY={profile}"],
                   check=True, stdout=subprocess.DEVNULL)
    cal = os.path.join(H.CAL_DIR, "cal_nominal.json")
    if not os.path.exists(cal):
        H.write_cal_files()
    silw = os.path.join(policy_profile.files(profile)["weights_dir"], run + ".silw")
    lib = H.SilLib(H.find_lib(), silw, cal, gait_hz=deploy_gait_hz(cfg))
    if ep.sil_shaper_hz(cfg):
        lib.set_shaper(ep.sil_shaper_hz(cfg))
    return H, lib, ep, cfg, policy_profile.run_inputs(run)


def make_env(ep, cfg, scene, chain=None, nominal=False):
    import paths
    secs, factory, _ = ep._registry()[scene]
    return factory, ep.make_env(cfg, secs, nominal, paths.resolve_plant(cfg["xml_path"]),
                                extra=ep.ENV_EXTRA[scene], servo_chain=chain)


def with_phase(env, obs):
    """`obs` with the phase in command channel 5 of its newest frame, as training feeds it
    (walker_env._phase_cmd). The referee's Driver writes its own command there: 0."""
    from walker_env import cmd_obs_slice
    obs = obs.copy()
    phase = min((env._rise_t0 + env._step_i * env.control_dt) / env.rise_secs, 1.0)
    obs[cmd_obs_slice(env).start + 5] = max(phase, 1.0 if env._recovered else 0.0)
    return obs


def episodes(opened, scene, seeds, column="fw",ramp=False, heading=0.0, chain=None, reference=True,
             wrong_side=False, release=None, push=None, imu_dead=None, imu_frozen=False):
    """[{seed, stood (the referee's verdict), state (the firmware's), up_s, limp_s (when the firmware gave
    up), off_max / off_s (until it stands: the largest angle to the recording, the longest time past the
    guard's 45 deg)}] of one scenario. column "py": the Python policy instead of the firmware, on the phase
    it was trained with; "referee": the same as eval_precision runs it, the newest frame's phase 0.
    release: every servo loses its torque at this second. push: the referee's random pushes, N.
    imu_dead: the IMU stops answering at this second; imu_frozen: it repeats its numbers instead (SilActAdapter)."""
    import numpy as np
    H, lib, ep, cfg, run_dir = opened
    if push:
        cfg = dict(cfg, _referee_push_force=push)           # eval_precision --push-force
    factory, env = make_env(ep, cfg, scene, chain)
    ep.sil_check_spec(H, env, lib)
    lib.set_ramp(ramp)
    py = None if column == "fw" else ep.load_policy(run_dir, env.observation_space.shape[0],
                                                    env.action_space.shape[0])
    out = []
    for seed in seeds:
        if py:
            pol = py if column == "referee" else (lambda obs: py(with_phase(env, obs)))
            r = ep.run_one(env, pol, factory, seed, False, float(env._nominal_h), 1.0)
            out.append(dict(seed=seed, column=column, stood=bool(r["success"]), up_s=r["metrics"]["time_to_stand"]))
            continue
        ad = H.SilActAdapter(lib, env, log=False, heading=heading, imu_dead=imu_dead, imu_frozen=imu_frozen)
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
        if wrong_side:
            # the attitude of a robot lying on its other side: the firmware starts the wrong part
            true = ad.attitude

            def flipped(up, true=true):
                w, x, y, z = true(up)
                return np.array([-z, y, -x, w])       # half a turn about the torso's own z axis
            ad.attitude = flipped
        seen = dict(limp=None, off=0.0, run=0, worst=0)

        def act(obs, ad=ad, seen=seen):
            a = ad(obs)
            t = env._step_i * env.control_dt
            if release is not None and t >= release:
                env.set_torque_enabled(False)      # the servos' own doing: the firmware is not told
            state, off, _, _ = lib.getup_state()
            if seen["limp"] is None and state in H.GETUP_LIMP:
                seen["limp"] = round(t, 2)
            if state == "running":
                seen["off"] = max(seen["off"], off)
                seen["run"] = seen["run"] + 1 if off > 45.0 else 0
                seen["worst"] = max(seen["worst"], seen["run"])
            return a
        r = ep.run_one(env, act, factory, seed, False, float(env._nominal_h), 1.0)
        state, off, frame, flail = lib.getup_state()
        out.append(dict(seed=seed, column=column, stood=bool(r["success"]), state=state, off_deg=round(off, 1),
                        frame=frame, flail=flail, up_s=r["metrics"]["time_to_stand"], limp_s=seen["limp"],
                        off_max=round(seen["off"], 1), off_s=round(seen["worst"] * 0.02, 2)))
    return out


class _With:
    """`lib` with some attributes replaced."""
    def __init__(self, lib, **kw):
        self.__dict__.update(kw, _lib=lib)

    def __getattr__(self, name):
        return getattr(self._lib, name)


def parity(opened, scene, seed=7):
    """The firmware against Python, tick by tick, over one get-up on the plant without noise. Python works
    out for itself, from the same observation, the policy's action (brax), and from its own reference and
    phase the goal, which it shapes in the shadow. Returns the largest differences: of the observation (all
    frames, the gait clock aside: it free-runs from a random start here, from 0 in the firmware) and of the
    action, until either side says the robot stands (from there the phase channel is 1); and of the goals
    served, in encoder ticks, after the first second (the two shapers are seeded differently)."""
    import numpy as np
    H, lib, ep, cfg, run_dir = opened
    factory, env = make_env(ep, cfg, scene, nominal=True)
    ep.sil_check_spec(H, env, lib)
    ad = H.SilActAdapter(lib, env, log=False)
    py = ep.load_policy(run_dir, env.observation_space.shape[0], env.action_space.shape[0])
    idx = [env._servo_names.index(n) for n in H.SPEC.joint_names]
    w = dict(ticks=0, obs=0.0, action=0.0, goal_ticks=0,stood_fw=None, stood_env=None)
    sent = {}
    real = env.set_firmware_goal

    def keep(goal, speed):
        sent["goal"] = np.array(goal)
        real(goal, speed)
    env.set_firmware_goal = keep

    def act(obs):
        k = env._step_i
        if k > 50:             # what the last step served against what the env would have
            want = env._quant_angle(env._shp_y[2])
            w["goal_ticks"] = max(w["goal_ticks"], int(np.rint(
                np.max(np.abs(sent["goal"][idx] - want[idx])) / H.RAD_PER_STEP)))
        a = ad(obs)
        state = lib.getup_state()[0]
        if w["stood_fw"] is None and state == "stood":
            w["stood_fw"] = k
        if w["stood_env"] is None and env._recovered:
            w["stood_env"] = k
        # reset's own frames, in the history of the first ticks, carry another phase
        if k >= H.SPEC.hist_len and w["stood_fw"] is None and w["stood_env"] is None:
            obs, fed = with_phase(env, obs), np.array(ad._last_targets.obs)
            for h in range(H.SPEC.hist_len):       # the free-running gait clock: the firmware's starts at 0
                p = h * H.SPEC.frame_dim + H.SPEC.off["phase"]
                obs[p:p + 2] = fed[p:p + 2]
            w["obs"] = max(w["obs"], float(np.max(np.abs(obs - fed))))
            w["action"] = max(w["action"], float(np.max(np.abs(
                np.clip(py(obs), -1, 1) - np.clip(np.asarray(a, dtype=float), -1, 1)))))
        w["ticks"] += 1
        return a
    r = ep.run_one(env, act, factory, seed, False, float(env._nominal_h), 1.0)
    return dict(w, stood=bool(r["success"]), state=lib.getup_state()[0], residual=lib.getup["residual"])


def refusals(opened):
    """What sil_check_spec says to a run that is not the firmware's: {case: message, or None if accepted}"""
    H, lib, ep, cfg, _ = opened
    other = next(c for c in map(config, PROFILES) if c["rise_ref_npz"] != cfg["rise_ref_npz"])
    cases = dict(own=cfg, other_recording=dict(cfg, rise_ref_npz=other["rise_ref_npz"]),
                 other_residual=dict(cfg, rise_ref_residual=cfg["rise_ref_residual"] * 2),
                 not_held=dict(cfg, rise_ref_hold=False), no_reference=dict(cfg, rise_ref_residual=0.0))
    out = {}
    for name, c in cases.items():
        env = make_env(ep, c, SCENES[0])[1]
        try:
            ep.sil_check_spec(H, env, lib)
            out[name] = None
        except SystemExit as e:
            out[name] = str(e)
    # the residual is the run's own: with it set, a student of the same recording is graded
    lib.set_getup_residual(cfg["rise_ref_residual"] * 2)
    ep.sil_check_spec(H, make_env(ep, cases["other_residual"], SCENES[0])[1], lib)
    out["residual_set"] = lib.getup["residual"] / cfg["rise_ref_residual"]
    return out


def _child(profile, *args):
    if not os.path.exists(policy_profile.files(profile)["spec_h"]):
        pytest.skip(f"build/policy/{profile} absent: `make policy`")
    env = dict(os.environ, BIMO_POLICY=profile, SIL_PROFILE=profile, JAX_PLATFORMS="cpu")
    p = subprocess.run([sys.executable, os.path.abspath(__file__), "--profile", profile, *args], env=env,
                       capture_output=True, text=True, timeout=900)
    assert p.returncode == 0, p.stdout[-2000:] + p.stderr[-4000:]
    return [json.loads(ln[len("RESULT "):]) for ln in p.stdout.splitlines() if ln.startswith("RESULT ")]


@pytest.mark.parametrize("scene", SCENES)
@pytest.mark.parametrize("profile", PROFILES)
def test_the_firmware_gets_up(profile, scene):
    """The takeover ramp and an arbitrary heading, as on the robot."""
    r = _child(profile, "--scenes", scene, "--seeds", "3", "--ramp", "--heading", "2.0")
    assert len(r) == 3 and all(e["stood"] and e["state"] == "stood" for e in r), r


@pytest.mark.parametrize("scene", SCENES)
@pytest.mark.parametrize("profile", PROFILES)
def test_every_goal_is_pythons(profile, scene):
    """A whole get-up: every goal within one encoder tick of the one Python makes from its own reference and
    phase, the same observation, and the same action from brax on Python's own observation. The
    firmware may count the robot as standing a little earlier or later (it has no height sensor)."""
    r, = _child(profile, "--parity", "--scenes", scene)
    assert r["residual"] == pytest.approx(config(profile)["rise_ref_residual"])
    assert r["stood"] and r["state"] == "stood" and r["ticks"] > 2000, r
    assert r["goal_ticks"] <= 1 and r["obs"] < 1e-4 and r["action"] < 1e-3, r
    assert abs(r["stood_fw"] - r["stood_env"]) <= 25, r


@pytest.mark.parametrize("profile", PROFILES)
def test_without_the_reference_it_does_not(profile):
    """The path is honest: the same firmware with the action over the full range does not stand up, and
    the get-up guard stops it."""
    r = _child(profile, "--scenes", "recover_supine_fwd", "--seeds", "2", "--no-reference")
    assert len(r) == 2 and all(not e["stood"] and e["state"] in ("off_reference", "not_up", "not_following")
                               for e in r), r


@pytest.mark.parametrize("scene", SCENES)
@pytest.mark.parametrize("profile", PROFILES)
def test_torque_lost_early_is_stopped(profile, scene):
    """The servos go limp 5 s in and the firmware is not told. On the front the robot then lies as the
    recording does, so its attitude says nothing for half a minute: only the joint rule can see it. On the
    back the attitude rule trips at about the same time."""
    r = _child(profile, "--scenes", scene, "--seeds", "2", "--ramp", "--heading", "2.0", "--release", "5")
    states = ("not_following",) if scene == "recover_prone_fwd" else ("not_following", "off_reference")
    assert len(r) == 2, r
    for e in r:
        assert not e["stood"] and e["state"] in states and 5.0 < e["limp_s"] < 11.0, r


@pytest.mark.parametrize("dead, frozen", ((-1.0, False), (5.0, False), (20.0, False), (-1.0, True), (5.0, True)))
@pytest.mark.parametrize("profile", PROFILES)
def test_a_silent_imu_ends_it(profile, dead, frozen):
    """Before the arm: never a torque. During the get-up: limp on the first tick past 100 ms, whatever the
    last attitude says; 20 ms later when the IMU does not fall silent but repeats its numbers."""
    r = _child(profile, "--scenes", "recover_prone_fwd", "--seeds", "2", "--ramp", f"--imu-dead={dead}",
               *["--imu-frozen"] * frozen)
    assert len(r) == 2, r
    t = dead + 0.1 + 0.02 * frozen
    for e in r:
        assert not e["stood"] and e["state"] == "imu_lost", r
        assert e["limp_s"] == 0.0 if dead < 0 else t < e["limp_s"] <= t + 0.0401, r


@pytest.mark.parametrize("profile", PROFILES)
def test_another_runs_motion_is_refused(profile):
    r, = _child(profile, "--refusals")
    assert r["own"] is None and r["residual_set"] == pytest.approx(2.0), r
    for case in ("other_recording", "other_residual", "not_held", "no_reference"):
        assert "deploy the run to a profile first" in (r[case] or ""), (case, r)


@pytest.mark.parametrize("profile", PROFILES)
def test_a_run_finds_the_profile_with_its_recording(profile, monkeypatch):
    """`eval_precision --sil` on any student picks the profile that plays its recording, whatever its residual."""
    import eval_precision as ep
    if not os.path.exists(policy_profile.files(profile)["spec_h"]):
        pytest.skip(f"build/policy/{profile} absent: `make policy`")
    monkeypatch.setattr(ep, "_run", lambda *a, **k: "")
    monkeypatch.setenv("BIMO_POLICY", "")            # restored afterwards: sil_profile_for exports its choice
    monkeypatch.delenv("SIL_PROFILE", raising=False)
    monkeypatch.delitem(sys.modules, "harness", raising=False)
    cfg = config(profile)
    assert ep.sil_profile_for(cfg["xml_path"], cfg) == profile
    assert ep.sil_profile_for(cfg["xml_path"], dict(cfg, rise_ref_residual=0.11)) == profile


def main():
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("--profile", default="v6ar", choices=PROFILES)
    ap.add_argument("--run", default=None, help="a student under sim/runs (default: the profile's own run)")
    ap.add_argument("--column", default="fw", help="fw (the firmware), py, referee (see episodes); several with commas")
    ap.add_argument("--scenes", default=",".join(SCENES))
    ap.add_argument("--seeds", type=int, default=8)
    ap.add_argument("--ramp", action="store_true")
    ap.add_argument("--heading", type=float, default=0.0)
    ap.add_argument("--servo-chain", default=None)
    ap.add_argument("--push-force", type=float, default=None)
    ap.add_argument("--no-reference", action="store_true")
    ap.add_argument("--wrong-side", action="store_true")
    ap.add_argument("--release", type=float, default=None, help="all servos lose their torque at this second")
    ap.add_argument("--parity", action="store_true")
    ap.add_argument("--refusals", action="store_true")
    ap.add_argument("--imu-dead", type=float, default=None, help="the IMU stops answering at this second")
    ap.add_argument("--imu-frozen", action="store_true", help="... or goes on answering with the same numbers")
    a =ap.parse_args()
    os.environ["BIMO_POLICY"] = os.environ["SIL_PROFILE"] = a.profile      # before the harness is imported
    opened = open_all(a.run)
    if a.refusals:
        print("RESULT " + json.dumps(refusals(opened)), flush=True)
        return
    for scene in a.scenes.split(","):
        if a.parity:
            print("RESULT " + json.dumps(parity(opened, scene)), flush=True)
            continue
        for column in a.column.split(","):
            r = episodes(opened, scene, [100 * i + 7 for i in range(a.seeds)], column, a.ramp, a.heading,
                         a.servo_chain, not a.no_reference, a.wrong_side, a.release, a.push_force, a.imu_dead,
                         a.imu_frozen)
            for e in r:
                print("RESULT " + json.dumps(e), flush=True)
            print(f"{scene} {column}: {sum(e['stood'] for e in r)}/{len(r)}", flush=True)


if __name__ == "__main__":
    main()
