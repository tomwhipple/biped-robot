"""The get-up profiles (v6ar, v6arkneel): what the firmware compiles in is the run's own (#454).

Each profile's obs/rise_ref.h is read back and compared with the run's committed config.json and the recording it
names: the residual, the length, every goal, gravity, where a start on the front begins. A profile that carried
another run's motion or residual would play a different get-up, and nothing on the robot would say so.
That the firmware then plays the table: firmware/host/test_getup.cpp and sim/sil/test_sil_getup.py."""
import fnmatch
import json
import os
import re
import sys

import numpy as np
import pytest

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
SIM = os.path.join(ROOT, "sim")
sys.path[:0] = [os.path.join(ROOT, "tools"), SIM, os.path.join(SIM, "mjx")]

import policy_profile  # noqa: E402


def _config(profile):
    run = policy_profile.read_manifest()[profile][0]
    with open(os.path.join(policy_profile.run_inputs(run), "config.json")) as f:
        return json.load(f)


PROFILES = [p for p in policy_profile.list_profiles() if float(_config(p).get("rise_ref_residual") or 0.0) > 0.0]


def _floats(text, name):
    body = re.search(name + r"\[[^=]*= \{(.*?)\};", text, re.S).group(1)
    return np.array([float(x) for x in re.findall(r"-?\d[\d.e+-]*", body)])


def _number(text, name):
    return float(re.search(name + r" = ([-\d.e+]+)f?;", text).group(1))


def test_the_profiles_and_their_motions():
    """v6ar is the first forward get-up, v6arkneel the kneeling one. `make deploy RUN=<student>
    POLICY=v6arkneel` changes the student, not the motion."""
    motion = {p: (_config(p)["rise_ref_npz"]) for p in PROFILES}
    assert motion == {"v6ar": "getup_ref_v6ar_fwd_supine.npz", "v6arkneel": "getup_ref_v6ar_fwdk_supine.npz"}


@pytest.mark.parametrize("profile", PROFILES)
def test_the_header_is_the_runs_reference(profile):
    import eval_precision as ep
    cfg, files = _config(profile), policy_profile.files(profile)
    if not os.path.exists(files["rise_ref_h"]):
        pytest.skip(f"build/policy/{profile} absent: `make policy`")
    with open(files["rise_ref_h"]) as f:
        text = f.read()
    with open(files["spec_h"]) as f:
        spec = f.read()
    npz = cfg["rise_ref_npz"]
    z = np.load(os.path.join(SIM, npz))
    assert ep.sil_rise_ref(files["spec_h"]) == (npz, pytest.approx(cfg["rise_ref_residual"]))
    n = int(_number(text, "kRiseFrames"))
    assert n == len(z["t"]) and float(z["control_dt"]) == pytest.approx(_number(spec, "kControlDt"))

    names = re.findall(r'"([^"]+)"', re.search(r"kJointNames\[kNumJoints\] = \{([^}]*)\}", spec).group(1))
    col = [[str(x) for x in z["joint_names"]].index(j) for j in names]
    want = np.clip(z["q"][:, col], _floats(spec, "kJointLo"), _floats(spec, "kJointHi"))
    assert np.max(np.abs(_floats(text, "kRiseQ").reshape(n, len(names)) - want)) < 1e-6

    w, x, y, h = z["qpos"][:, 3:7].T
    up = np.stack([2 * (x * h - w * y), 2 * (y * h + w * x), 1 - 2 * (x * x + y * y)], 1)
    assert np.max(np.abs(_floats(text, "kRiseGravity").reshape(n, 3) - up)) < 1e-6

    # the start on the front: the frame the referee starts it at, face down, low and nearly at rest
    k = int(_number(text, "kRiseProneStart"))
    assert k * 0.02 == pytest.approx(ep.ref_prone_phase(npz), abs=0.011)
    assert up[k, 0] < -0.9 and z["qpos"][k, 2] < 0.1 and up[0, 0] > 0.9
    assert k < int(_number(text, "kRiseStandFrom")) < n


@pytest.mark.parametrize("profile", PROFILES)
def test_a_changed_recording_rebuilds_its_profile(profile):
    """The recording is a prerequisite of the policy sets in mk/firmware.mk: re-recorded, `make policy` runs
    again and fails on the pinned header instead of keeping a stale one."""
    with open(os.path.join(ROOT, "mk", "firmware.mk")) as f:
        rule = next(ln for ln in f if ln.startswith("build/policy/$(1)/.net:"))
    globs = re.search(r"\$\(wildcard ([^)]*)\)", rule).group(1).split()
    npz = "sim/" + _config(profile)["rise_ref_npz"]
    assert any(fnmatch.fnmatch(npz, g) for g in globs), (npz, globs)
