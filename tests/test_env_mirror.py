"""The MJX training env's step is left/right mirror-exact (#413).

sim/mjx/env_mirror.py's selftest builds the env from the LG recipe's flags
(train_mjx.build_env_kw, as the trainer does), symmetrizes the plant (the
as-built legs are the same parts on both sides, so the plant itself is not a
mirror image: that is physics, reported by `env_mirror.py --run ...`, not a
code fault), pins the per-episode draws symmetric, and steps a state s with
actions a and its mirror Ms with Ma, in float64. Every state leaf, the obs,
the reward and each reward term separately must then mirror to float noise.

Measured 2026-12-15: physics leaves <= 3e-15, float32-stored leaves (shaper,
obs) <= 3e-8, reward terms <= 4e-7 (w_action_acc: float32 sums in another
order); the imitation reference 9e-16. With the as-built plant the same step
mismatches by 4.6e-5 rad in qpos after ONE step, so the tolerances below
catch any asymmetry of that size or larger.

Runs in a subprocess: x64 is process-global in JAX. ~2 min on one core set.
"""
import json
import os
import subprocess
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
TOOL = os.path.join(HERE, "..", "sim", "mjx", "env_mirror.py")
sys.path.insert(0, os.path.join(HERE, "..", "sim", "mjx"))


def _selftest():
    env = dict(os.environ, JAX_PLATFORMS="cpu", CUDA_VISIBLE_DEVICES="", JAX_ENABLE_X64="1")
    p = subprocess.run([sys.executable, TOOL, "--selftest"], env=env, text=True,
                       capture_output=True, timeout=1200)
    assert p.returncode == 0, p.stderr[-4000:]
    return json.loads(p.stdout.strip().splitlines()[-1])


def test_env_step_is_mirror_exact():
    from env_mirror import F32_FIELDS
    r = _selftest()
    assert r["ref"] < 1e-12, f"imitation reference not mirrored: {r['ref']:.3e} rad"
    assert not [row for row in r["plant"] if row[3] > 1e-8], \
        f"symmetrized plant still has L/R differences: {r['plant']}"
    assert all(d == [0.0, 0.0] for d in r["done"]), "a side fell during the check"
    bad = {k: v for k, v in r["state"].items()
           if v > (1e-6 if k in F32_FIELDS or k == "reward" else 1e-9)}
    assert not bad, f"state not mirrored: {bad}"
    bad = {k: v for k, v in r["terms"].items() if v > 1e-5}
    assert not bad, f"reward terms not mirrored: {bad}"
