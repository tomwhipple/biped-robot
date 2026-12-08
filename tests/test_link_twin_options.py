"""link/link_twin.py's options for a commander under test (pi/bipedd's suite): --bind, --ready-file,
--record, --power and --control. Without them the twin is what it was (tests/test_tui_e2e.py and
the other console tests hold that)."""
import json
import os
import socket
import subprocess
import sys
import time

from conftest import free_udp_ports

ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), ".."))
sys.path.insert(0, os.path.join(ROOT, "link"))

import link_twin  # noqa: E402
import protocol as P  # noqa: E402

REQ = P.FLAG_POSE | P.FLAG_ATT | P.FLAG_PWR


def test_fault_commands_parse():
    f = link_twin.Faults()
    assert f.apply("batt 2") and f.batt == 2
    assert f.apply("pack 9800") and f.pack_mv == 9800
    assert f.apply("servo_err 0x4") and f.servo_err == 4
    assert f.apply("cal 0") and f.arm_allowed is False
    assert f.apply("fall") and f.fall
    assert f.apply("restart") and f.restart
    assert f.apply("silence 0.5") and f.silent_until > time.monotonic()
    assert f.apply("mute 0.5") and f.mute_until > time.monotonic()
    assert f.apply("")
    for bad in ("batt", "batt x", "pack -1", "cal 2", "silence -1", "mute -1", "mute", "bogus",
                "fall now"):
        assert not f.apply(bad), bad


class Peer:
    def __init__(self, port, tlm):
        self.port = port
        self.rx = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.rx.bind(("127.0.0.1", tlm))
        self.rx.settimeout(0.05)
        self.seq = 1

    def send(self, flags):
        self.rx.sendto(P.encode_command(self.seq, 0.0, 0.0, flags), ("127.0.0.1", self.port))
        self.seq += 1

    def beacons(self, seconds):
        out, end = [], time.monotonic() + seconds
        while time.monotonic() < end:
            try:
                out.append(P.decode_telemetry(self.rx.recv(256)))
            except socket.timeout:
                pass
        return out


def test_record_power_and_control(tmp_path):
    base = free_udp_ports(2)
    port, tlm = base, base + 1
    ready, record = tmp_path / "ready", tmp_path / "rec.jsonl"
    states = tmp_path / "states.jsonl"
    twin = subprocess.Popen(
        [sys.executable, os.path.join(ROOT, "link", "link_twin.py"), "--port", str(port),
         "--tlm-port", str(tlm), "--bind", "127.0.0.1", "--ready-file", str(ready),
         "--record", str(record), "--state-log", str(states), "--power", "--control", "--quiet"],
        stdin=subprocess.PIPE, stdout=subprocess.PIPE, stderr=subprocess.STDOUT)
    peer = Peer(port, tlm)

    def control(line):
        twin.stdin.write((line + "\n").encode())
        twin.stdin.flush()

    try:
        end = time.monotonic() + 10
        while not ready.exists():
            assert time.monotonic() < end and twin.poll() is None
            time.sleep(0.02)
        assert ready.read_text().split() == [str(port), str(tlm)]
        peer.send(REQ)
        b = peer.beacons(0.5)
        assert b and b[-1].pwr is not None and b[-1].pwr.pack_mv == 11400 and b[-1].pwr.batt == 0
        assert b[-1].state is P.LinkState.BENCH
        # two lines in one write: both apply
        control("pack 9800\nbatt 2")
        control("servo_err 4")
        b = peer.beacons(0.5)
        assert b[-1].pwr.pack_mv == 9800 and b[-1].pwr.batt == 2 and b[-1].servo_err == 4
        # no PWR asked: no power block, as before
        peer.send(P.FLAG_POSE)
        assert peer.beacons(0.4)[-1].pwr is None
        # out of reach: no beacon, frames recorded as dropped
        control("silence 1.0")
        time.sleep(0.15)
        peer.beacons(0.1)                              # what was on its way before
        peer.send(REQ)
        assert peer.beacons(0.4) == []
        assert peer.beacons(1.0)                       # back, to the last commander
        # a one-way link: the frame arrives (recorded, not silent), no beacon goes out
        control("mute 1.0")
        time.sleep(0.15)
        peer.beacons(0.1)
        peer.send(REQ)
        assert peer.beacons(0.4) == []
        assert peer.beacons(1.0)
        # a reboot: no commander until the next frame, then BENCH with no verdict
        control("restart")
        time.sleep(0.2)
        peer.beacons(0.1)
        assert peer.beacons(0.4) == []
        peer.send(REQ)
        b = peer.beacons(0.4)
        assert b and P.diag_arm_result(b[-1].diag) is P.ArmResult.NONE
        recs = [json.loads(ln) for ln in record.read_text().splitlines()]
        assert [r["flags"] for r in recs] == [REQ, P.FLAG_POSE, REQ, REQ, REQ]
        assert [r["silent"] for r in recs] == [False, False, True, False, False]
        assert all(r["len"] == 14 and "t" in r for r in recs)
        # never armed: one line, benched with torque off
        logged = [json.loads(ln) for ln in states.read_text().splitlines()]
        assert [(s["state"], s["torque"]) for s in logged] == [("BENCH", False)]
    finally:
        twin.terminate()
        twin.wait(5)
        peer.rx.close()
