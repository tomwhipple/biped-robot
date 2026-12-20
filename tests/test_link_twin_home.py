"""link/link_twin.py's home is the firmware's (firmware/main/cli.cpp homeAll + homeVerify, home_pose.h):
the joints slew to the home pose in one minimum-jerk move timed by the longest move at 300 steps/s
(2.5..8 s), then 700 ms later the hip rolls take up their play (each 5 deg out and back, 600 ms moves +
250 ms settles), then the readback says DISARMED_HOME and torque is released. Until then the beacon says
HOME_PENDING with torque on, and its pose block (and the flight records) carry the slew."""
import json
import math
import os
import re
import subprocess
import sys
import time

from conftest import free_udp_ports

ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), ".."))
sys.path.insert(0, os.path.join(ROOT, "link"))

import link_twin  # noqa: E402
import protocol as P  # noqa: E402
from test_link_twin_options import Peer  # noqa: E402

CLI = os.path.join(ROOT, "firmware", "main", "cli.cpp")
HOME_POSE = os.path.join(ROOT, "firmware", "main", "home_pose.h")


def _const(name, text):
    m = re.search(rf"\b{name}\s*=\s*(-?[\d.]+)f?L?;", text)
    assert m, name
    return float(m.group(1))


def test_constants_are_the_firmwares():
    """The twin's numbers are read off the firmware's source, so a firmware change fails here."""
    cli = open(CLI).read()
    assert _const("kHomeStepsPerSec", cli) == link_twin.HOME_STEPS_PER_SEC
    assert _const("kHomeWiggleDeg", cli) == link_twin.HOME_WIGGLE_DEG
    assert _const("kHomeWiggleMs", cli) == link_twin.HOME_WIGGLE_MS
    assert _const("kHomeWiggleSettleMs", cli) == link_twin.HOME_WIGGLE_SETTLE_MS
    assert "if (dur_ms < 2500L) dur_ms = 2500L;" in cli and link_twin.HOME_MIN_MS == 2500
    assert "if (dur_ms > 8000L) dur_ms = 8000L;" in cli and link_twin.HOME_MAX_MS == 8000
    assert "const long slew_ms = dur_ms + 700L;" in cli and link_twin.HOME_SETTLE_MS == 700
    assert "homePowered(out, kHomeStepsPerSec)" in cli
    body = open(HOME_POSE).read().split("kHomeDeg[obs::kNumBusJoints] = {", 1)[1].split("};", 1)[0]
    degs = tuple(float(x) for x in re.findall(r"(-?[\d.]+)f,", body))
    assert degs == link_twin.HOME_DEG


def test_slew_timing_and_profile():
    start = (0.0,) * 13 + (0.0, 0.0, 0.0, 0.0)
    h = link_twin.HomeSlew(1000.0, start)
    # the elbows' 100 deg fold is the longest move: 1138 ticks at 300 steps/s
    assert h.worst == round(math.radians(100) * 4096 / (2 * math.pi)) == 1138
    assert h.move_ms == 1138 * 1000 // 300 == 3793
    assert h.done_ms == 1000 + 3793 + 700 + 4 * (600 + 250)
    assert h.angles(1000.0) == start
    # minimum-jerk: half way at half time, still at the ends
    mid = h.angles(1000 + 3793 / 2)
    assert abs(mid[14] - math.radians(-50)) < 2e-3
    assert abs(h.angles(1000 + 3793)[14] - math.radians(-100)) < 2e-3
    # the play take-up: left roll (bus 4) out +57 ticks, back; then the right (bus 0) out -57, back
    t1 = 1000 + 3793 + 700
    tick = 2 * math.pi / 4096
    assert abs(h.angles(t1 + 600)[4] - 57 * tick) < 1e-9 and h.angles(t1 + 600)[0] == 0.0
    assert abs(h.angles(t1 + 850 + 600)[4]) < 1e-9
    assert abs(h.angles(t1 + 1700 + 600)[0] + 57 * tick) < 1e-9
    assert h.angles(h.done_ms) == h.final
    # a short move is never shorter than 2.5 s; a long one never longer than 8 s
    near = link_twin.HomeSlew(0.0, h.final)
    assert near.worst == 0 and near.move_ms == 2500
    far = link_twin.HomeSlew(0.0, (3.0,) * 17)
    assert far.move_ms == 8000


def _beacons(peer, n, timeout):
    """The next beacons, at least `n` of them, however late a loaded machine makes the twin."""
    got, end = [], time.monotonic() + timeout
    while len(got) < n:
        assert time.monotonic() < end, f"{len(got)} of {n} beacons in {timeout} s"
        got += peer.beacons(0.1)
    return got


def _verdict(b):
    return P.diag_arm_result(b.diag)


def test_home_end_to_end(tmp_path):
    """A HOME edge on the wire: HOME_PENDING with torque on while the pose beacon slews to the home pose
    at the firmware's rate, then DISARMED_HOME, torque released, joints resting at the home pose."""
    base = free_udp_ports(2)
    port, tlm = base, base + 1
    ready, states = tmp_path / "ready", tmp_path / "states.jsonl"
    twin = subprocess.Popen(
        [sys.executable, os.path.join(ROOT, "link", "link_twin.py"), "--port", str(port),
         "--tlm-port", str(tlm), "--bind", "127.0.0.1", "--ready-file", str(ready),
         "--state-log", str(states)],
        stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True)
    peer = Peer(port, tlm)
    try:
        end = time.monotonic() + 10
        while not ready.exists():
            assert time.monotonic() < end and twin.poll() is None
            time.sleep(0.02)
        peer.send(P.FLAG_POSE)
        _beacons(peer, 1, 5.0)
        peer.send(P.FLAG_POSE | P.FLAG_HOME)
        peer.send(P.FLAG_POSE)
        # A beacon the twin sent before it read the edge can still arrive, with no verdict in it (#416).
        # The home starts with the first HOME_PENDING, which must come soon.
        seen, end = [], time.monotonic() + 2.0        # (twin's clock s, verdict, elbow rad)
        while not any(v is P.ArmResult.HOME_PENDING for _, v, _ in seen):
            assert time.monotonic() < end, f"no HOME_PENDING in 2 s: {seen}"
            seen += [(b.t_us / 1e6, _verdict(b), b.joints[14]) for b in peer.beacons(0.1)]
        first = next(i for i, (_, v, _) in enumerate(seen) if v is P.ArmResult.HOME_PENDING)
        assert all(v is P.ArmResult.NONE for _, v, _ in seen[:first]), seen[:first + 1]
        seen, end = seen[first:], time.monotonic() + 14.0
        while seen[-1][1] is not P.ArmResult.DISARMED_HOME:
            assert time.monotonic() < end, f"no DISARMED_HOME in 14 s: {seen[-3:]}"
            peer.send(P.FLAG_POSE)                    # keep the pose block coming
            seen += [(b.t_us / 1e6, _verdict(b), b.joints[14]) for b in peer.beacons(0.2)]
        done = next(i for i, (_, v, _) in enumerate(seen) if v is P.ArmResult.DISARMED_HOME)
        assert {v for _, v, _ in seen[:done]} == {P.ArmResult.HOME_PENDING}, seen
        # the elbow folds smoothly and monotonically to -100 deg, not in a jump
        qs = [q for _, _, q in seen[:done]]
        assert all(b <= a + 2e-3 for a, b in zip(qs, qs[1:])), qs
        assert any(math.radians(-90) < q < math.radians(-10) for q in qs), qs
        assert abs(qs[-1] - math.radians(-100)) < 2e-3
        # it rests there, released
        peer.send(P.FLAG_POSE)
        rest = _beacons(peer, 4, 5.0)
        assert all(abs(b.joints[14] - math.radians(-100)) < 2e-3 for b in rest)
        assert all(_verdict(b) is P.ArmResult.DISARMED_HOME for b in rest)
        m = re.search(r"over (\d+) ms ", open_lines(twin)[0])
        move_ms = int(m.group(1))
        assert 2500 <= move_ms <= 8000
        log = [json.loads(line) for line in states.read_text().splitlines()]
        assert [(s["state"], s["torque"]) for s in log] == \
            [("BENCH", False), ("BENCH", True), ("BENCH", False)], log
        # the verdict comes when the firmware's would: move (>= 2.5 s) + 0.7 s + 3.4 s of hip take-up.
        # Both ends are the twin's own stamps, so the wait for it to read the edge, and this process's
        # for its beacons, are not in the time. The home starts on the tick that turns torque on.
        t_on = log[1]["t"] + (time.time() - time.monotonic())   # on the beacons' clock
        t_done = seen[done][0] - t_on
        expect = (move_ms + 700 + 3400) / 1000.0
        assert expect - 0.3 < t_done < expect + 0.6, (t_done, expect)
    finally:
        twin.terminate()
        twin.wait(5)
        peer.rx.close()


def open_lines(twin):
    """The twin's `home:` announcement lines, read once it has been stopped."""
    twin.terminate()
    out = twin.communicate(timeout=5)[0]
    return [ln for ln in out.splitlines() if "home:" in ln]
