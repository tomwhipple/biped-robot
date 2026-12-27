"""experiments/policy/heading-hold/grade_hold.py against flailguard::HeadingHold: the numbers of
firmware/host/test_flailguard.cpp testHeadingHold, the config in the header, and HOLD_K=0 = plain grade."""
import os
import re
import subprocess
import sys

ROOT = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..")
MOD = os.path.join(ROOT, "experiments", "policy", "heading-hold")


def _run(code, **env):
    e = dict(os.environ, JAX_PLATFORMS="cpu", CUDA_VISIBLE_DEVICES="", **env)
    subprocess.run([sys.executable, "-c", f"import sys, math; sys.path.insert(0, {MOD!r})\n" + code],
                   env=e, cwd=ROOT, check=True)


def test_matches_the_firmware_host_test():
    _run("""
import grade_hold as G
R = math.pi / 180; near = lambda a, b, t=1e-6: abs(a - b) < t
h = G.HeadingHold(k=1.0)
assert h.update(0.3, 0, False, .02) == 0 and h.update(0.3, 0, True, .02) == 0
assert near(h.update(0.3 + 10 * R, 0, True, .02), -10 * R)
assert near(h.update(0.3 - 20 * R, 0, True, .02), 20 * R)
assert near(h.update(0.3 + 80 * R, 0, True, .02), -0.5)
assert h.update(1.0, 0, False, .02) == 0 and h.err == 0
t = G.HeadingHold(k=1.0); yaw = 0.0; t.update(yaw, .5, True, .02)
for _ in range(100):
    yaw += .5 * .02; assert abs(t.update(yaw, .5, True, .02)) < 1e-9
t = G.HeadingHold(k=1.0); t.update(3.1, 0, True, .02)
assert near(t.update(-3.1, 0, True, .02), -(2 * math.pi - 6.2))
import grade
assert grade.fw_command is G._fw and grade._episode_loop is G._held_loop
""")


def test_k_zero_is_the_plain_grade():
    _run("import grade_hold as G, grade; assert grade.fw_command is G._fw_command", HOLD_K="0")


def test_defaults_are_the_firmwares():
    src = open(os.path.join(ROOT, "firmware/components/flailguard/include/flailguard/heading_hold.h")).read()
    py = open(os.path.join(MOD, "grade_hold.py")).read()
    assert re.search(r"float k = 1\.0f;", src) and '"HOLD_K", "1.0"' in py
    assert re.search(r"float wz_max = 0\.5f;", src) and "WZ_MAX, WZ_TOTAL = 0.5, 1.0" in py
