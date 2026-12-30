"""`make deploy` refuses a run the firmware cannot drive (#454).

A run with rise_ref_residual or walk_ref_residual set trained as reference(t) + residual * action
(sim/walker_env.py _action_to_ctrl). The firmware plays that for a get-up with the hold contract
(rise_ref_hold; components/getup) and for a walk around controller analytic7 with R7's residual map
(components/walkref); a get-up without the hold, or any other walking reference, it does not. The configs
below carry the keys and values of robot_getup_x4k_s128r24an3 (the forward get-up),
robot_v9_walk_r7_labc_s128r24d1 (the R7 walk as trained, on analytic3) and cf7_r7_labc_s128r24d1 (the same
policy on analytic7); the runs themselves are gitignored, but for the deployed ones."""
import json
import os
import subprocess
import sys

import pytest

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(ROOT, "tools"))

import policy_profile  # noqa: E402

GETUP = {"action_map": "full", "imu_obs": True, "xml_path": "bimo_biped_v6ar_meas.xml",
         "rise_ref_npz": "getup_ref_v6ar_fwd_supine.npz", "rise_ref_residual": 0.15, "rise_ref_hold": True}
WALK = {"action_map": "full", "imu_obs": True, "xml_path": "bimo_biped_v6ar_meas_sole.xml",
        "walk_ref": "analytic3", "walk_ref_residual": 0.15, "walk_ref_residual_pitch": 0.05}
WALK7 = dict(WALK, walk_ref="analytic7", walk_ref_feedback=True, gait_clock=True, ext_cmd=True,
             clock_stand_coast=1.5707963, fw_shaper_hz=8.0, cmd_stand_band=0.05)
NOT_PLAYED = [dict(walk_ref="analytic9"), dict(walk_ref="analytic"), dict(walk_ref="sim/walk_ref_v6ar_v7.npz"),
              dict(walk_ref=None), dict(walk_ref_residual=0.2), dict(walk_ref_residual_pitch=None),
              dict(walk_ref_residual_pitch=0.15), dict(walk_ref_residual_pitch_react=0.15),
              dict(walk_ref_feedback=False), dict(gait_clock=False), dict(speed_clock=True),
              dict(clock_stand_freeze=True), dict(clock_stand_coast=None), dict(cmd_stand_band=0.02),
              dict(ext_cmd=False), dict(stance_trim=True), dict(fw_shaper_hz=None)]
RESIDUAL = [(dict(GETUP, rise_ref_hold=False), "rise_ref_residual"), (WALK, "walk_ref_residual"),
            (dict(GETUP, **WALK), "walk_ref_residual"), (dict(GETUP, **WALK7), "walk_ref_residual")]


@pytest.fixture(autouse=True)
def no_opt_out(monkeypatch):
    monkeypatch.delenv(policy_profile.SIL_ONLY_ENV, raising=False)


@pytest.mark.parametrize("cfg,key", RESIDUAL)
def test_deploy_refuses_before_it_writes_anything(tmp_path, monkeypatch, cfg, key):
    run = tmp_path / "src" / "residual_run"
    os.makedirs(run)
    (run / "config.json").write_text(json.dumps(cfg))
    (run / "params.pkl").write_bytes(b"x")
    monkeypatch.setattr(policy_profile, "RUN_INPUTS", str(tmp_path / "runs"))
    monkeypatch.setattr(policy_profile, "gen", lambda *a, **k: pytest.fail("generated a refused run"))
    monkeypatch.setattr(policy_profile, "write_manifest", lambda *a, **k: pytest.fail("wrote the manifest"))
    with pytest.raises(SystemExit, match=f"residual_run: it trained with {key} 0.15"):
        policy_profile.deploy(str(run), profile="v6ar")
    assert not os.path.exists(tmp_path / "runs")


@pytest.mark.parametrize("cfg", [
    GETUP, WALK7, dict(WALK7, cmd_stand_band=None), {}, {"rise_ref_residual": None, "walk_ref_residual": None}, {"rise_ref_residual": 0.0},
    # a tracked reference without the residual map: the action map is the firmware's
    {"rise_ref_npz": "getup_ref_v6ar.npz", "w_rise_ref": 8.0}])
def test_other_runs_pass(cfg):
    assert policy_profile.refuse_reference_residual(cfg, "run") is None


@pytest.mark.parametrize("change", NOT_PLAYED, ids=lambda c: "%s=%s" % next(iter(c.items())))
def test_a_walk_the_firmware_does_not_play_is_refused(change):
    """One setting off the reference in the firmware is enough, and the refusal names it (a residual of 0
    aside: that run has no reference to play)."""
    cfg = dict(WALK7, **change)
    with pytest.raises(SystemExit, match=next(iter(change))):
        policy_profile.refuse_reference_residual(cfg, "run")


def test_every_deployed_run_passes():
    for run, _ in policy_profile.read_manifest().values():
        with open(os.path.join(policy_profile.run_inputs(run), "config.json")) as f:
            assert policy_profile.refuse_reference_residual(json.load(f), run) is None


def _weights_header(tmp_path, sil_only):
    """gen_policy_weights.py on the v6ar set's own net, its config given the walk's residual."""
    pytest.importorskip("jax")
    run, _ = policy_profile.read_manifest()["v6ar"]
    files = policy_profile.files("v6ar")
    with open(os.path.join(policy_profile.run_inputs(run), "config.json")) as f:
        cfg = json.load(f)
    cfg.pop("test_net", None)               # it alone would make the header a placeholder
    cfg["walk_ref_residual"] = WALK["walk_ref_residual"]
    (tmp_path / "config.json").write_text(json.dumps(cfg))
    # its two outputs go to tmp_path, not into build/policy/v6ar/
    code = ("import sys; sys.path.insert(0, sys.argv.pop(1)); import policy_profile as P; "
            "out = sys.argv.pop(1); real = P.files; "
            "P.files = lambda p=None: dict(real(p), weights_h=out + '/weights.h', "
            "policy_vectors_h=out + '/vectors.h'); "
            "import gen_policy_weights as G; G.main()")
    env = {k: v for k, v in os.environ.items() if k != policy_profile.SIL_ONLY_ENV}
    if sil_only:
        env[policy_profile.SIL_ONLY_ENV] = "1"
    p = subprocess.run([sys.executable, "-c", code, os.path.join(ROOT, "tools"), str(tmp_path),
                        "--silw", os.path.join(files["weights_dir"], run + ".silw"),
                        "--run-dir", str(tmp_path), "--profile", "v6ar", "--quant", "none"],
                       cwd=ROOT, env=env, capture_output=True, text=True, timeout=300)
    return p, tmp_path / "weights.h"


def test_weights_header_is_refused_or_cannot_arm(tmp_path):
    p, header = _weights_header(tmp_path, sil_only=False)
    assert p.returncode != 0 and "walk_ref_residual" in p.stderr and not header.exists()


def test_sil_only_header_is_a_placeholder(tmp_path):
    p, header = _weights_header(tmp_path, sil_only=True)
    assert p.returncode == 0, p.stderr[-2000:]
    assert "kWeightsArePlaceholder = true;" in header.read_text()
