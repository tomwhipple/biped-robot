"""The get-up a robot would run, end to end: the v6ar profile's firmware (its recorded reference, its
residual, its phase, its guards) with its own goal ticks on the plant's servos (SilActAdapter's direct
path). Nothing in Python adds the reference or knows the phase, so a firmware that does not reproduce
the motion does not stand up here.

Each cell runs in one subprocess (sim/sil/harness.py binds to one profile per process) on the referee's
own scenario, plant and verdict. ~4 s an episode. Skips where the run's artifacts are absent
(sim/runs/<run>, sim/sil/weights/<run>.silw; both gitignored).

By hand, the referee's 8 seeds:
    .venv/bin/python sim/sil/test_sil_getup.py [--scenes recover_prone_fwd] [--seeds 8] [--ramp]
        [--heading 2.0] [--servo-chain measured] [--no-reference]
"""
import argparse
import json
import os
import re
import subprocess
import sys

import pytest

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(os.path.dirname(HERE))
sys.path[:0] = [ROOT, os.path.join(ROOT, "sim"), os.path.join(ROOT, "sim", "mjx"), os.path.join(ROOT, "tools")]
import policy_profile  # noqa: E402

PROFILE = "v6ar"
SCENES = ("recover_supine_fwd", "recover_prone_fwd")


def run_name():
    txt = open(policy_profile.files(PROFILE)["spec_h"]).read()
    return re.search(r'kRunName\s*=\s*"([^"]+)"', txt).group(1)


def episodes(scene, seeds, ramp=False, heading=0.0, chain=None, reference=True, wrong_side=False,
             release=None):
    """[{seed, stood (the referee's verdict), state (the firmware's), up_s, limp_s (when the firmware
    gave up)}] of one scenario. release: every servo loses its torque at this second."""
    import numpy as np
    import paths
    import eval_precision as ep
    run = run_name()
    run_dir = os.path.join(ROOT, "sim", "runs", run)
    with open(os.path.join(run_dir, "config.json")) as f:
        cfg = json.load(f)
    H, lib, _ = ep.sil_setup(run, run_dir, verbose=False, profile=PROFILE)
    secs, factory, _ = ep._registry()[scene]
    env = ep.make_env(cfg, secs, False, paths.resolve_plant(cfg["xml_path"]), extra=ep.ENV_EXTRA[scene],
                      servo_chain=chain)
    ep.sil_check_spec(H, env)
    lib.set_ramp(ramp)
    out = []
    for seed in seeds:
        ad = H.SilActAdapter(lib, env, log=False, heading=heading)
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
        limp = []

        def act(obs, ad=ad, limp=limp):
            a = ad(obs)
            t = env._step_i * env.control_dt
            if release is not None and t >= release:
                env.set_torque_enabled(False)      # the servos' own doing: the firmware is not told
            if not limp and lib.getup_state()[0] in H.GETUP_LIMP:
                limp.append(round(t, 2))
            return a
        r = ep.run_one(env, act, factory, seed, False, float(env._nominal_h), 1.0)
        state, off, frame, flail = lib.getup_state()
        out.append(dict(seed=seed, stood=bool(r["success"]), state=state, off_deg=round(off, 1),
                        frame=frame, flail=flail, up_s=r["metrics"]["time_to_stand"],
                        limp_s=limp[0] if limp else None))
    return out


class _With:
    """`lib` with some attributes replaced."""
    def __init__(self, lib, **kw):
        self.__dict__.update(kw, _lib=lib)

    def __getattr__(self, name):
        return getattr(self._lib, name)


def _child(*args):
    run = run_name()
    need = [os.path.join(ROOT, "sim", "runs", run, f) for f in ("config.json", "params.pkl")]
    need.append(os.path.join(HERE, "weights", run + ".silw"))
    gone = [os.path.relpath(p, ROOT) for p in need if not os.path.exists(p)]
    if gone:
        pytest.skip(f"{', '.join(gone)} absent (gitignored)")
    env = dict(os.environ, BIMO_POLICY=PROFILE, SIL_PROFILE=PROFILE, JAX_PLATFORMS="cpu")
    p = subprocess.run([sys.executable, os.path.abspath(__file__), *args], env=env, capture_output=True,
                       text=True, timeout=900)
    assert p.returncode == 0, p.stdout[-2000:] + p.stderr[-4000:]
    return [json.loads(ln[len("RESULT "):]) for ln in p.stdout.splitlines() if ln.startswith("RESULT ")]


@pytest.mark.parametrize("scene", SCENES)
def test_the_firmware_gets_up(scene):
    """The takeover ramp and an arbitrary heading, as on the robot."""
    r = _child("--scenes", scene, "--seeds", "3", "--ramp", "--heading", "2.0")
    assert len(r) == 3 and all(e["stood"] and e["state"] == "stood" for e in r), r


def test_without_the_reference_it_does_not():
    """The path is honest: the same firmware with the action over the full range does not stand up, and
    the get-up guard stops it."""
    r = _child("--scenes", "recover_supine_fwd", "--seeds", "2", "--no-reference")
    assert len(r) == 2 and all(not e["stood"] and e["state"] in ("off_reference", "not_up", "not_following")
                               for e in r), r


@pytest.mark.parametrize("scene", SCENES)
def test_torque_lost_early_is_stopped(scene):
    """The servos go limp 5 s in and the firmware is not told. On the front the robot then lies as the
    recording does, so its attitude says nothing until 37 s: only the joint rule can see it. On the back
    the attitude rule trips at about the same time."""
    r = _child("--scenes", scene, "--seeds", "2", "--ramp", "--heading", "2.0", "--release", "5")
    states = ("not_following",) if scene == "recover_prone_fwd" else ("not_following", "off_reference")
    assert len(r) == 2, r
    for e in r:
        assert not e["stood"] and e["state"] in states and 5.0 < e["limp_s"] < 11.0, r


def main():
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("--scenes", default=",".join(SCENES))
    ap.add_argument("--seeds", type=int, default=8)
    ap.add_argument("--ramp", action="store_true")
    ap.add_argument("--heading", type=float, default=0.0)
    ap.add_argument("--servo-chain", default=None)
    ap.add_argument("--no-reference", action="store_true")
    ap.add_argument("--wrong-side", action="store_true")
    ap.add_argument("--release", type=float, default=None, help="all servos lose their torque at this second")
    a = ap.parse_args()
    for scene in a.scenes.split(","):
        r = episodes(scene, [100 * i + 7 for i in range(a.seeds)], a.ramp, a.heading, a.servo_chain,
                     not a.no_reference, a.wrong_side, a.release)
        for e in r:
            print("RESULT " + json.dumps(e), flush=True)
        print(f"{scene}: {sum(e['stood'] for e in r)}/{len(r)}", flush=True)


if __name__ == "__main__":
    main()
